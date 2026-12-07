// SPDX-License-Identifier: Apache-2.0
#include "manager_ipc/link.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace manager_ipc {

namespace {

// Fills `addr` for `path`, or returns false when it does not fit (the terminating NUL included).
bool make_address(std::string_view path, sockaddr_un& addr) {
  addr = sockaddr_un{};
  addr.sun_family = AF_UNIX;
  if (path.empty() || path.size() >= sizeof(addr.sun_path)) return false;
  std::memcpy(addr.sun_path, path.data(), path.size());
  return true;
}

// Never blocks: a blocking AF_UNIX connect waits without a timeout while the listener's backlog
// is full, so a stuck listener would hang the caller.
// A full backlog fails with EAGAIN instead.
int connect_fd(const sockaddr_un& addr) {
  const int fd = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) return -1;
  int rc = 0;
  do {
    rc = ::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
  } while (rc != 0 && errno == EINTR);
  if (rc != 0) {
    const int saved = errno;
    ::close(fd);
    errno = saved;
    return -1;
  }
  return fd;
}

ListenResult failure(ListenError error, int sys_errno = 0) {
  ListenResult r;
  r.error = error;
  r.sys_errno = sys_errno;
  return r;
}

// The exclusive lock on "<path>.lock" that a listener holds for its lifetime.
// Only its holder probes, unlinks or binds the socket path, so no listener between its bind() and
// listen() (whose socket refuses connections as a stale one does) loses its path to another.
struct PathLock {
  int fd{-1};
  dev_t dev{0};
  ino_t ino{0};
  int sys_errno{0};
  bool busy{false};
};

// Takes the lock without waiting: busy when another listener holds it.
// A lock file unlinked or replaced by its previous holder between our open() and flock() is not the
// path's lock any more, so the open is tried again.
PathLock lock_path(const std::string& path) {
  PathLock l;
  for (int attempt = 0; attempt < 8; ++attempt) {
    const int fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) {
      l.sys_errno = errno;
      return l;
    }
    int rc = 0;
    do {
      rc = ::flock(fd, LOCK_EX | LOCK_NB);
    } while (rc != 0 && errno == EINTR);
    if (rc != 0) {
      const int saved = errno;
      ::close(fd);
      l.busy = saved == EWOULDBLOCK;
      l.sys_errno = saved;
      return l;
    }
    struct stat held {};
    struct stat named {};
    if (::fstat(fd, &held) != 0) {
      l.sys_errno = errno;
      ::close(fd);
      return l;
    }
    if (::lstat(path.c_str(), &named) == 0 && named.st_dev == held.st_dev &&
        named.st_ino == held.st_ino) {
      l.fd = fd;
      l.dev = held.st_dev;
      l.ino = held.st_ino;
      return l;
    }
    ::close(fd);
  }
  l.sys_errno = EAGAIN;
  return l;
}

// Unlinks the lock file while still holding it, then lets it go.
// A waiting opener then finds its file gone and opens the path again.
void unlock_path(const std::string& path, int fd, dev_t dev, ino_t ino) {
  if (fd < 0) return;
  struct stat named {};
  if (::lstat(path.c_str(), &named) == 0 && named.st_dev == dev && named.st_ino == ino) {
    ::unlink(path.c_str());
  }
  ::close(fd);
}

}  // namespace

const char* to_string(LinkFault fault) {
  switch (fault) {
    case LinkFault::kNoHello:
      return "no_hello";
    case LinkFault::kSeqGap:
      return "seq_gap";
    case LinkFault::kRepeat:
      return "repeat";
    case LinkFault::kForeignManager:
      return "foreign_manager";
    case LinkFault::kForeignLinkSession:
      return "foreign_link_session";
  }
  return "unknown";
}

std::optional<LinkFault> LinkSequencer::accept(const Header& header) {
  if (fault_) return fault_;
  if (header.kind == Kind::kHello) {
    if (greeted_) {
      fault_ = LinkFault::kRepeat;
    } else if (header.msg_seq != 0) {
      fault_ = LinkFault::kSeqGap;
    } else {
      greeted_ = true;
      manager_ = header.manager;
      link_session_ = header.link_session;
      last_seq_ = 0;
    }
    return fault_;
  }
  if (!greeted_) {
    fault_ = LinkFault::kNoHello;
  } else if (header.manager != manager_) {
    fault_ = LinkFault::kForeignManager;
  } else if (header.link_session != link_session_) {
    fault_ = LinkFault::kForeignLinkSession;
  } else if (header.msg_seq <= last_seq_) {
    fault_ = LinkFault::kRepeat;
  } else if (header.msg_seq != last_seq_ + 1) {
    fault_ = LinkFault::kSeqGap;
  } else {
    last_seq_ = header.msg_seq;
  }
  return fault_;
}

std::optional<Header> LinkSequencer::next_status_header(std::uint64_t sent_ns) {
  if (!greeted_ || fault_) return std::nullopt;
  Header h;
  h.kind = Kind::kStatus;
  h.manager = manager_;
  h.link_session = link_session_;
  h.msg_seq = ++status_seq_;
  h.payload_len = static_cast<std::uint32_t>(kStatusPayload);
  h.sent_ns = sent_ns;
  return h;
}

const char* to_string(IoStatus status) {
  switch (status) {
    case IoStatus::kOk:
      return "ok";
    case IoStatus::kWouldBlock:
      return "would_block";
    case IoStatus::kClosed:
      return "closed";
    case IoStatus::kTruncated:
      return "truncated";
    case IoStatus::kError:
      return "error";
  }
  return "unknown";
}

Connection::Connection(Connection&& other) noexcept : fd_(other.fd_) { other.fd_ = -1; }

Connection& Connection::operator=(Connection&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) ::close(fd_);
    fd_ = other.fd_;
    other.fd_ = -1;
  }
  return *this;
}

Connection::~Connection() {
  if (fd_ >= 0) ::close(fd_);
}

IoStatus Connection::send(std::span<const std::uint8_t> datagram) {
  ssize_t n = 0;
  do {
    n = ::send(fd_, datagram.data(), datagram.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
  } while (n < 0 && errno == EINTR);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) return IoStatus::kWouldBlock;
    if (errno == EPIPE || errno == ECONNRESET || errno == ENOTCONN) return IoStatus::kClosed;
    return IoStatus::kError;
  }
  // A SOCK_SEQPACKET send is all or nothing; anything else is not this socket type.
  return static_cast<std::size_t>(n) == datagram.size() ? IoStatus::kOk : IoStatus::kError;
}

RecvResult Connection::recv(std::span<std::uint8_t> buffer) {
  RecvResult r;
  ssize_t n = 0;
  do {
    // MSG_TRUNC returns the datagram's real length, so an oversized one is seen, never split.
    n = ::recv(fd_, buffer.data(), buffer.size(), MSG_DONTWAIT | MSG_TRUNC);
  } while (n < 0 && errno == EINTR);
  if (n < 0) {
    r.error = errno;
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      r.status = IoStatus::kWouldBlock;
    } else if (errno == ECONNRESET || errno == ENOTCONN) {
      r.status = IoStatus::kClosed;
    } else {
      r.status = IoStatus::kError;
    }
    return r;
  }
  r.size = static_cast<std::size_t>(n);
  // A zero-length read is the peer's close; the protocol has no empty datagram, so a peer that
  // sent one is dropped all the same.
  if (n == 0) {
    r.status = IoStatus::kClosed;
  } else if (r.size > buffer.size()) {
    r.status = IoStatus::kTruncated;
  } else {
    r.status = IoStatus::kOk;
  }
  return r;
}

std::optional<uid_t> Connection::peer_uid() const {
  ucred cred{};
  socklen_t len = sizeof(cred);
  if (::getsockopt(fd_, SOL_SOCKET, SO_PEERCRED, &cred, &len) != 0 || len != sizeof(cred)) {
    return std::nullopt;
  }
  return cred.uid;
}

const char* to_string(ListenError error) {
  switch (error) {
    case ListenError::kNone:
      return "none";
    case ListenError::kPathTooLong:
      return "path_too_long";
    case ListenError::kInUse:
      return "in_use";
    case ListenError::kNotSocket:
      return "not_socket";
    case ListenError::kSystem:
      return "system";
  }
  return "unknown";
}

ListenResult Listener::open(std::string_view path) {
  sockaddr_un addr{};
  if (path.find('\0') != std::string_view::npos) return failure(ListenError::kSystem, EINVAL);
  if (!make_address(path, addr)) return failure(ListenError::kPathTooLong);

  const std::string lock_name = std::string(path) + ".lock";
  const PathLock lock = lock_path(lock_name);
  if (lock.busy) return failure(ListenError::kInUse, lock.sys_errno);
  if (lock.fd < 0) return failure(ListenError::kSystem, lock.sys_errno);
  ListenResult r = open_locked(addr, path);
  if (r.listener) {
    r.listener->lock_fd_ = lock.fd;
    r.listener->lock_dev_ = lock.dev;
    r.listener->lock_ino_ = lock.ino;
  } else {
    unlock_path(lock_name, lock.fd, lock.dev, lock.ino);
  }
  return r;
}

ListenResult Listener::open_locked(const sockaddr_un& addr, std::string_view path) {
  struct stat st {};
  if (::lstat(addr.sun_path, &st) == 0) {
    if (!S_ISSOCK(st.st_mode)) return failure(ListenError::kNotSocket);
    const int probe = connect_fd(addr);
    if (probe >= 0) {
      ::close(probe);
      return failure(ListenError::kInUse);
    }
    if (errno == ECONNREFUSED) {
      // Nobody listens, and no listener holds the lock: a stale path left by a process that ended
      // without unlinking it.
      if (::unlink(addr.sun_path) != 0 && errno != ENOENT) {
        return failure(ListenError::kSystem, errno);
      }
    } else if (errno == EAGAIN || errno == EINPROGRESS || errno == EPROTOTYPE) {
      // A listener with a full backlog, or a socket of another type, is alive there.
      // It is not ours to remove.
      return failure(ListenError::kInUse);
    } else if (errno != ENOENT) {
      return failure(ListenError::kSystem, errno);
    }
  } else if (errno != ENOENT) {
    return failure(ListenError::kSystem, errno);
  }

  const int fd = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) return failure(ListenError::kSystem, errno);
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
    const int saved = errno;
    ::close(fd);
    return failure(saved == EADDRINUSE ? ListenError::kInUse : ListenError::kSystem, saved);
  }
  struct stat bound {};
  if (::listen(fd, 4) != 0 || ::lstat(addr.sun_path, &bound) != 0) {
    const int saved = errno;
    ::close(fd);
    ::unlink(addr.sun_path);
    return failure(ListenError::kSystem, saved);
  }
  ListenResult r;
  r.listener = Listener(fd, std::string(path), bound.st_dev, bound.st_ino);
  return r;
}

Listener::Listener(Listener&& other) noexcept
    : fd_(other.fd_),
      lock_fd_(other.lock_fd_),
      path_(std::move(other.path_)),
      dev_(other.dev_),
      ino_(other.ino_),
      lock_dev_(other.lock_dev_),
      lock_ino_(other.lock_ino_) {
  other.fd_ = -1;
  other.lock_fd_ = -1;
}

Listener& Listener::operator=(Listener&& other) noexcept {
  if (this != &other) {
    close_and_unlink();
    fd_ = other.fd_;
    lock_fd_ = other.lock_fd_;
    path_ = std::move(other.path_);
    dev_ = other.dev_;
    ino_ = other.ino_;
    lock_dev_ = other.lock_dev_;
    lock_ino_ = other.lock_ino_;
    other.fd_ = -1;
    other.lock_fd_ = -1;
  }
  return *this;
}

Listener::~Listener() { close_and_unlink(); }

void Listener::close_and_unlink() {
  if (fd_ < 0) return;
  // Only the socket this listener bound: a later listener may already own the path.
  struct stat st {};
  if (::lstat(path_.c_str(), &st) == 0 && st.st_dev == dev_ && st.st_ino == ino_) {
    ::unlink(path_.c_str());
  }
  ::close(fd_);
  fd_ = -1;
  // The lock goes last, so no other listener touches the path before this one has left it.
  unlock_path(path_ + ".lock", lock_fd_, lock_dev_, lock_ino_);
  lock_fd_ = -1;
}

std::optional<Connection> Listener::accept() {
  int fd = -1;
  do {
    fd = ::accept4(fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) return std::nullopt;
  return Connection(fd);
}

std::optional<Connection> connect_client(std::string_view path) {
  sockaddr_un addr{};
  if (path.find('\0') != std::string_view::npos || !make_address(path, addr)) return std::nullopt;
  const int fd = connect_fd(addr);
  if (fd < 0) return std::nullopt;
  return Connection(fd);
}

}  // namespace manager_ipc

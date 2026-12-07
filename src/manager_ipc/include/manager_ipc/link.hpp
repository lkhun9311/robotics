// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <sys/types.h>
#include <sys/un.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "manager_ipc/messages.hpp"

namespace manager_ipc {

enum class LinkFault : std::uint8_t {
  kNoHello,             // a message before Hello
  kSeqGap,              // msg_seq skipped ahead, or a Hello whose msg_seq is not 0
  kRepeat,              // msg_seq not above the last one, or a second Hello
  kForeignManager,      // manager differs from the Hello's
  kForeignLinkSession,  // link_session differs from the Hello's
};

const char* to_string(LinkFault fault);

// Sequencing of one link (D6).
// Hello carries msg_seq 0, the next message 1, and each later one exactly one more.
// Every fault drops the link, so the first fault is latched and returned for every later header.
// A new link starts with a new sequencer.
class LinkSequencer {
 public:
  std::optional<LinkFault> accept(const Header& header);

  bool greeted() const { return greeted_; }
  std::uint64_t manager() const { return manager_; }
  std::uint64_t link_session() const { return link_session_; }

  // The header of the next Status on this link: the Hello's manager and link_session, and the
  // controller's own msg_seq counting from 1.
  // Nothing before Hello, and nothing once a fault has dropped the link.
  std::optional<Header> next_status_header(std::uint64_t sent_ns);

 private:
  bool greeted_{false};
  std::optional<LinkFault> fault_;
  std::uint64_t manager_{0};
  std::uint64_t link_session_{0};
  std::uint64_t last_seq_{0};
  std::uint64_t status_seq_{0};
};

enum class IoStatus : std::uint8_t {
  kOk,
  kWouldBlock,  // nothing to read, or the send buffer is full
  kClosed,      // the peer closed (a zero-length read) or reset the connection
  kTruncated,   // the datagram is larger than the buffer; its real size is reported
  kError,       // any other failure; errno is in `error`
};

const char* to_string(IoStatus status);

struct RecvResult {
  IoStatus status{IoStatus::kError};
  // The datagram's full size, also when it was truncated.
  std::size_t size{0};
  int error{0};
};

// One AF_UNIX SOCK_SEQPACKET connection.
// Send and receive never block; poll fd() to wait.
class Connection {
 public:
  explicit Connection(int fd) : fd_(fd) {}
  Connection(Connection&& other) noexcept;
  Connection& operator=(Connection&& other) noexcept;
  Connection(const Connection&) = delete;
  Connection& operator=(const Connection&) = delete;
  ~Connection();

  // One whole datagram or nothing.
  IoStatus send(std::span<const std::uint8_t> datagram);
  RecvResult recv(std::span<std::uint8_t> buffer);

  // The peer's uid from SO_PEERCRED.
  std::optional<uid_t> peer_uid() const;

  int fd() const { return fd_; }

 private:
  int fd_{-1};
};

enum class ListenError : std::uint8_t {
  kNone,
  kPathTooLong,  // does not fit sun_path
  kInUse,        // a live listener answers on the path
  kNotSocket,    // the path exists and is not a socket; it is left alone
  kSystem,       // a system call failed; errno is in `error`
};

const char* to_string(ListenError error);

struct ListenResult;

// The controller's listening socket at `path`.
// It holds an exclusive flock on "<path>.lock" for its lifetime.
// The destructor unlinks the path if it still names the socket this listener bound, then the lock
// file if it is still the one it holds, and lets the lock go.
class Listener {
 public:
  // A lock held by another listener is kInUse, and nothing at the path is touched.
  // Holding the lock, an existing socket at `path` is unlinked only if connecting to it is refused
  // (a stale path).
  // A live listener there is kInUse and is not touched.
  static ListenResult open(std::string_view path);

  Listener(Listener&& other) noexcept;
  Listener& operator=(Listener&& other) noexcept;
  Listener(const Listener&) = delete;
  Listener& operator=(const Listener&) = delete;
  ~Listener();

  // A pending connection, or nothing when none is waiting or accept failed.
  std::optional<Connection> accept();

  int fd() const { return fd_; }
  const std::string& path() const { return path_; }

 private:
  Listener(int fd, std::string path, dev_t dev, ino_t ino)
      : fd_(fd), path_(std::move(path)), dev_(dev), ino_(ino) {}
  // open() past the lock, which the caller holds.
  static ListenResult open_locked(const sockaddr_un& addr, std::string_view path);
  void close_and_unlink();

  int fd_{-1};
  int lock_fd_{-1};
  std::string path_;
  dev_t dev_{0};
  ino_t ino_{0};
  dev_t lock_dev_{0};
  ino_t lock_ino_{0};
};

struct ListenResult {
  std::optional<Listener> listener;
  ListenError error{ListenError::kNone};
  int sys_errno{0};
};

// The manager's side: connects to the listener at `path`.
// Never blocks: a listener whose backlog is full gives nothing, as does a missing one.
std::optional<Connection> connect_client(std::string_view path);

}  // namespace manager_ipc

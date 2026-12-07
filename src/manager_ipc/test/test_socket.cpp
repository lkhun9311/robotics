// SPDX-License-Identifier: Apache-2.0
// Real AF_UNIX SOCK_SEQPACKET sockets in a fresh temporary directory per test.
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include "link_fixture.hpp"
#include "manager_ipc/link.hpp"

namespace mi = manager_ipc;

namespace {

bool readable(int fd, int timeout_ms = 2000) {
  pollfd p{fd, POLLIN, 0};
  return ::poll(&p, 1, timeout_ms) == 1;
}

// Listener plus one accepted server connection and its client.
struct Pair {
  mi::Listener listener;
  mi::Connection server;
  mi::Connection client;
};

std::optional<Pair> make_pair(const std::string& path) {
  auto opened = mi::Listener::open(path);
  if (!opened.listener) return std::nullopt;
  auto client = mi::connect_client(path);
  if (!client) return std::nullopt;
  if (!readable(opened.listener->fd())) return std::nullopt;
  auto server = opened.listener->accept();
  if (!server) return std::nullopt;
  return Pair{std::move(*opened.listener), std::move(*server), std::move(*client)};
}

}  // namespace

TEST_F(Link, SeqpacketKeepsBoundaries) {
  auto pair = make_pair(path_);
  ASSERT_TRUE(pair);
  std::vector<std::uint8_t> big(28 * 1024);
  for (std::size_t i = 0; i < big.size(); ++i) big[i] = static_cast<std::uint8_t>(i * 7);
  const std::vector<std::uint8_t> small = {1, 2, 3};
  ASSERT_EQ(pair->client.send(big), mi::IoStatus::kOk);
  ASSERT_EQ(pair->client.send(small), mi::IoStatus::kOk);

  std::vector<std::uint8_t> buf(64 * 1024);
  ASSERT_TRUE(readable(pair->server.fd()));
  auto r = pair->server.recv(buf);
  ASSERT_EQ(r.status, mi::IoStatus::kOk);
  ASSERT_EQ(r.size, big.size());
  EXPECT_TRUE(std::equal(big.begin(), big.end(), buf.begin()));
  r = pair->server.recv(buf);
  ASSERT_EQ(r.status, mi::IoStatus::kOk);
  ASSERT_EQ(r.size, small.size());
  EXPECT_TRUE(std::equal(small.begin(), small.end(), buf.begin()));
  EXPECT_EQ(pair->server.recv(buf).status, mi::IoStatus::kWouldBlock);

  // A datagram larger than the buffer is reported with its real size, never split.
  ASSERT_EQ(pair->client.send(big), mi::IoStatus::kOk);
  ASSERT_EQ(pair->client.send(small), mi::IoStatus::kOk);
  ASSERT_TRUE(readable(pair->server.fd()));
  std::vector<std::uint8_t> tiny(100);
  r = pair->server.recv(tiny);
  EXPECT_EQ(r.status, mi::IoStatus::kTruncated);
  EXPECT_EQ(r.size, big.size());
  r = pair->server.recv(buf);
  ASSERT_EQ(r.status, mi::IoStatus::kOk);
  EXPECT_EQ(r.size, small.size());
}

TEST_F(Link, PeerCloseIsSeen) {
  auto pair = make_pair(path_);
  ASSERT_TRUE(pair);
  const std::vector<std::uint8_t> last = {9};
  ASSERT_EQ(pair->client.send(last), mi::IoStatus::kOk);
  { mi::Connection gone = std::move(pair->client); }
  std::vector<std::uint8_t> buf(16);
  ASSERT_TRUE(readable(pair->server.fd()));
  // What was sent before the close is still delivered, then the close.
  auto r = pair->server.recv(buf);
  EXPECT_EQ(r.status, mi::IoStatus::kOk);
  EXPECT_EQ(r.size, 1u);
  ASSERT_TRUE(readable(pair->server.fd()));
  EXPECT_EQ(pair->server.recv(buf).status, mi::IoStatus::kClosed);
  EXPECT_EQ(pair->server.send(last), mi::IoStatus::kClosed);
}

TEST_F(Link, StalePathReplaced) {
  // A socket bound at the path and closed without unlinking: connect is refused.
  {
    const int fd = ::socket(AF_UNIX, SOCK_SEQPACKET, 0);
    ASSERT_GE(fd, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path_.c_str(), sizeof(addr.sun_path) - 1);
    ASSERT_EQ(::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
    ::close(fd);
  }
  struct stat st {};
  ASSERT_EQ(::lstat(path_.c_str(), &st), 0);
  ASSERT_TRUE(S_ISSOCK(st.st_mode));

  auto pair = make_pair(path_);
  ASSERT_TRUE(pair);
  const std::vector<std::uint8_t> one = {1};
  EXPECT_EQ(pair->client.send(one), mi::IoStatus::kOk);
}

TEST_F(Link, LivePathRefused) {
  auto first = mi::Listener::open(path_);
  ASSERT_TRUE(first.listener) << mi::to_string(first.error);
  auto second = mi::Listener::open(path_);
  EXPECT_FALSE(second.listener);
  EXPECT_EQ(second.error, mi::ListenError::kInUse);
  // The live listener is untouched: a new client still reaches it.
  // The probe connection of the refused open is pending too, so drain both.
  auto client = mi::connect_client(path_);
  ASSERT_TRUE(client);
  ASSERT_TRUE(readable(first.listener->fd()));
  int accepted = 0;
  while (first.listener->accept()) ++accepted;
  EXPECT_EQ(accepted, 2);

  // A path that is not a socket is never removed.
  const std::string file = dir_ + "/plain";
  std::ofstream(file) << "x";
  auto not_socket = mi::Listener::open(file);
  EXPECT_FALSE(not_socket.listener);
  EXPECT_EQ(not_socket.error, mi::ListenError::kNotSocket);
  EXPECT_TRUE(std::filesystem::exists(file));

  auto too_long = mi::Listener::open(dir_ + "/" + std::string(200, 'a'));
  EXPECT_EQ(too_long.error, mi::ListenError::kPathTooLong);
}

// A listener that never accepts: once its backlog is full, neither a client nor a second open may
// wait for it.
// SIGALRM ends the test binary if either call blocks.
TEST_F(Link, FullBacklogNeverBlocks) {
  auto live = mi::Listener::open(path_);
  ASSERT_TRUE(live.listener);
  ::alarm(10);
  std::vector<mi::Connection> queued;
  std::optional<mi::Connection> next;
  while (queued.size() < 64 && (next = mi::connect_client(path_))) {
    queued.push_back(std::move(*next));
  }
  EXPECT_FALSE(next.has_value());
  EXPECT_GT(queued.size(), 0u);
  EXPECT_LT(queued.size(), 64u);
  auto second = mi::Listener::open(path_);
  ::alarm(0);
  EXPECT_FALSE(second.listener);
  EXPECT_EQ(second.error, mi::ListenError::kInUse);
  EXPECT_TRUE(std::filesystem::exists(path_));
  // The live listener still serves the connections it queued.
  int accepted = 0;
  while (live.listener->accept()) ++accepted;
  EXPECT_EQ(static_cast<std::size_t>(accepted), queued.size());
}

TEST_F(Link, ListenerUnlinksItsPathOnly) {
  {
    auto opened = mi::Listener::open(path_);
    ASSERT_TRUE(opened.listener);
    EXPECT_TRUE(std::filesystem::exists(path_));
  }
  EXPECT_FALSE(std::filesystem::exists(path_));
  EXPECT_FALSE(mi::connect_client(path_).has_value());
}

TEST_F(Link, PeerUidReported) {
  auto pair = make_pair(path_);
  ASSERT_TRUE(pair);
  EXPECT_EQ(pair->server.peer_uid(), ::geteuid());
  EXPECT_EQ(pair->client.peer_uid(), ::geteuid());
}

TEST_F(Link, FullSendBufferReportsWouldBlock) {
  auto pair = make_pair(path_);
  ASSERT_TRUE(pair);
  std::vector<std::uint8_t> datagram(mi::kMaxDatagram);
  int sent = 0;
  mi::IoStatus last = mi::IoStatus::kOk;
  // The server never reads; the bound keeps a broken test from looping forever.
  for (; sent < 100000; ++sent) {
    last = pair->client.send(datagram);
    if (last != mi::IoStatus::kOk) break;
  }
  EXPECT_EQ(last, mi::IoStatus::kWouldBlock);
  EXPECT_GT(sent, 0);
  // Reading what was queued frees room again.
  // The sender becomes writable only once most of its buffer is back, so one read is not enough.
  std::vector<std::uint8_t> buf(mi::kMaxDatagram);
  int drained = 0;
  while (pair->server.recv(buf).status == mi::IoStatus::kOk) ++drained;
  EXPECT_EQ(drained, sent);
  pollfd p{pair->client.fd(), POLLOUT, 0};
  ASSERT_EQ(::poll(&p, 1, 2000), 1);
  EXPECT_EQ(pair->client.send(datagram), mi::IoStatus::kOk);
}

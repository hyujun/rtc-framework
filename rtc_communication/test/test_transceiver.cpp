// ── test_transceiver.cpp ────────────────────────────────────────────────────
// Integration tests for rtc::Transceiver<Codec> driven by FakeCodec over a
// 127.0.0.1 loopback. The Transceiver owns a UdpTransport receiver and a
// jthread decode loop; these tests validate the full StartRecv → external
// send → GetLatestState() → Stop pipeline.
//
// Covers:
//   - Lifecycle: StartRecv() spins up the recv jthread; Stop() joins cleanly
//   - Decode path: external sender's payload reaches latest_state_
//   - Callback path: registered callback is invoked per decoded packet
//   - Send path: Transceiver::Send() reaches an external receiver
// ─────────────────────────────────────────────────────────────────────────────
#include "rtc_base/testing/rlimit_nproc_guard.hpp"
#include "rtc_base/testing/wait_until.hpp"
#include "rtc_communication/transceiver.hpp"
#include "rtc_communication/udp/udp_socket.hpp"
#include "rtc_communication/udp/udp_transport.hpp"
#include "test/fake_codec.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <span>
#include <system_error>
#include <thread>

namespace {

using rtc::test::FakeCodec;
using rtc::test::FakePacket;

constexpr auto kPollInterval = std::chrono::milliseconds(2);
constexpr auto kPollDeadline = std::chrono::milliseconds(500);

[[nodiscard]] int GetBoundPort(int fd) {
  sockaddr_in addr{};
  socklen_t len = sizeof(addr);
  if (::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) < 0) {
    return -1;
  }
  return ntohs(addr.sin_port);
}

// UdpTransport::Open() skips bind when bind_port == 0. To get a kernel-
// assigned free port, briefly bind a probe UdpSocket, capture its port, then
// close it and hand the port to UdpTransport. Tiny TOCTOU window — acceptable
// for a single-process localhost test.
[[nodiscard]] int PickFreeLoopbackPort() {
  rtc::UdpSocket probe;
  if (!probe.Bind("127.0.0.1", 0))
    return -1;
  return GetBoundPort(probe.fd());
}

// ── Transceiver: receives a packet sent by an external UDP socket ───────────
TEST(TransceiverTest, ReceivesExternalPacket) {
  const int port = PickFreeLoopbackPort();
  ASSERT_GT(port, 0);

  rtc::UdpTransportConfig cfg{};
  cfg.bind_address = "127.0.0.1";
  cfg.bind_port = port;
  cfg.recv_timeout_ms = 50;  // short so Stop() returns promptly

  auto transport = std::make_unique<rtc::UdpTransport>(cfg);
  rtc::Transceiver<FakeCodec> rx(std::move(transport));

  ASSERT_TRUE(rx.StartRecv());

  rtc::UdpSocket sender;
  ASSERT_TRUE(sender.Connect("127.0.0.1", port));

  const FakePacket pkt{.sequence = 42, .payload = -7};
  std::array<uint8_t, sizeof(FakePacket)> buf{};
  std::memcpy(buf.data(), &pkt, sizeof(FakePacket));
  ASSERT_EQ(sender.Send(buf), static_cast<ssize_t>(sizeof(FakePacket)));

  ASSERT_TRUE(
      rtc::testing::WaitUntil([&] { return rx.recv_count() >= 1; }, kPollDeadline, kPollInterval))
      << "Transceiver did not decode any packet within deadline";

  const FakePacket got = rx.GetLatestState();
  EXPECT_EQ(got.sequence, 42u);
  EXPECT_EQ(got.payload, -7);

  rx.Stop();
  EXPECT_FALSE(rx.IsRunning());
}

// ── Transceiver: invokes the registered callback per decoded packet ─────────
TEST(TransceiverTest, InvokesCallbackOnDecode) {
  const int port = PickFreeLoopbackPort();
  ASSERT_GT(port, 0);

  rtc::UdpTransportConfig cfg{};
  cfg.bind_address = "127.0.0.1";
  cfg.bind_port = port;
  cfg.recv_timeout_ms = 50;

  auto transport = std::make_unique<rtc::UdpTransport>(cfg);
  rtc::Transceiver<FakeCodec> rx(std::move(transport));

  std::atomic<int> cb_count{0};
  std::atomic<int32_t> last_payload{0};
  ASSERT_TRUE(rx.SetCallback([&](const FakePacket& p) {
    last_payload.store(p.payload, std::memory_order_relaxed);
    cb_count.fetch_add(1, std::memory_order_relaxed);
  }));

  ASSERT_TRUE(rx.StartRecv());

  rtc::UdpSocket sender;
  ASSERT_TRUE(sender.Connect("127.0.0.1", port));

  for (int i = 1; i <= 3; ++i) {
    const FakePacket pkt{.sequence = static_cast<uint32_t>(i), .payload = i * 100};
    std::array<uint8_t, sizeof(FakePacket)> buf{};
    std::memcpy(buf.data(), &pkt, sizeof(FakePacket));
    ASSERT_EQ(sender.Send(buf), static_cast<ssize_t>(sizeof(FakePacket)));
  }

  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return cb_count.load(std::memory_order_relaxed) >= 3; },
                                      kPollDeadline, kPollInterval));
  EXPECT_EQ(last_payload.load(), 300);

  rx.Stop();
}

// ── Transceiver: short / oversized datagrams are silently dropped ───────────
TEST(TransceiverTest, ShortDatagramIsIgnored) {
  const int port = PickFreeLoopbackPort();
  ASSERT_GT(port, 0);

  rtc::UdpTransportConfig cfg{};
  cfg.bind_address = "127.0.0.1";
  cfg.bind_port = port;
  cfg.recv_timeout_ms = 50;

  auto transport = std::make_unique<rtc::UdpTransport>(cfg);
  rtc::Transceiver<FakeCodec> rx(std::move(transport));

  ASSERT_TRUE(rx.StartRecv());

  rtc::UdpSocket sender;
  ASSERT_TRUE(sender.Connect("127.0.0.1", port));

  const std::array<uint8_t, 3> truncated{1, 2, 3};
  ASSERT_EQ(sender.Send(truncated), 3);

  // Wait briefly to confirm no packet is decoded.
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(rx.recv_count(), 0u);

  rx.Stop();
}

// ── Transceiver: Send() path reaches an external receiver ───────────────────
TEST(TransceiverTest, SendPathReachesExternalReceiver) {
  // External receiver socket bound on a free loopback port.
  rtc::UdpSocket external_recv;
  ASSERT_TRUE(external_recv.Bind("127.0.0.1", 0));
  external_recv.SetRecvTimeout(500);
  const int recv_port = GetBoundPort(external_recv.fd());
  ASSERT_GT(recv_port, 0);

  // Transceiver wired to send-only (no bind).
  rtc::UdpTransportConfig cfg{};
  cfg.target_address = "127.0.0.1";
  cfg.target_port = recv_port;

  auto transport = std::make_unique<rtc::UdpTransport>(cfg);
  rtc::Transceiver<FakeCodec> tx(std::move(transport));

  // Open transport without spinning a recv thread (no bind port configured).
  ASSERT_TRUE(tx.transport()->Open());

  const FakePacket pkt{.sequence = 99, .payload = 12345};
  ASSERT_TRUE(tx.Send(pkt));
  EXPECT_EQ(tx.send_count(), 1u);

  std::array<uint8_t, sizeof(FakePacket)> buf{};
  const ssize_t n = external_recv.Recv(buf);
  ASSERT_EQ(n, static_cast<ssize_t>(sizeof(FakePacket)));

  FakePacket got{};
  std::memcpy(&got, buf.data(), sizeof(FakePacket));
  EXPECT_EQ(got.sequence, 99u);
  EXPECT_EQ(got.payload, 12345);
}

// ── Transceiver: a recv thread that cannot be created rolls StartRecv back ──
// pthread_create is refused (RLIMIT_NPROC lowered). StartRecv must report the
// failure the way it reports a failed Open(): false, not running, transport
// closed — so the UDP port is free and a retry succeeds.
TEST(TransceiverTest, StartRecvSpawnFailureRollsBack) {
  if (!rtc::testing::NprocLimitBites()) {
    RecordProperty("thread_create_failure_path",
                   "NOT_EVALUATED (privileged: RLIMIT_NPROC does not bind)");
    GTEST_SKIP() << "RLIMIT_NPROC does not refuse thread creation in this process";
  }
  const int port = PickFreeLoopbackPort();
  ASSERT_GT(port, 0);
  rtc::UdpTransportConfig cfg{};
  cfg.bind_address = "127.0.0.1";
  cfg.bind_port = port;
  cfg.recv_timeout_ms = 50;
  rtc::Transceiver<FakeCodec> rx(std::make_unique<rtc::UdpTransport>(cfg));

  bool started = true;
  bool threw = false;
  {
    rtc::testing::ScopedNprocLimit limit;
    ASSERT_TRUE(limit.Lowered());
    try {
      started = rx.StartRecv();
    } catch (const std::system_error&) {
      threw = true;
    }
  }
  EXPECT_FALSE(threw) << "StartRecv() reports failure by returning false";
  EXPECT_FALSE(started);
  EXPECT_FALSE(rx.IsRunning()) << "IsRunning() reports a recv thread that was never created";
  EXPECT_FALSE(rx.transport()->is_open()) << "the failed start left the transport open";

  ASSERT_TRUE(rx.StartRecv()) << "the retry could not reopen the port";
  EXPECT_TRUE(rx.IsRunning());
  rx.Stop();
}

// ── Transceiver: restart right after Stop() ─────────────────────────────────
// Stop() does not join, and closing a socket does not wake a thread blocked in
// recv() on it: the stopped loop holds the old socket until its recv timeout,
// so the port stays bound. StartRecv() must wait for that loop before it
// reopens, or the bind fails.
TEST(TransceiverTest, RestartRightAfterStopSucceeds) {
  const int port = PickFreeLoopbackPort();
  ASSERT_GT(port, 0);
  rtc::UdpTransportConfig cfg{};
  cfg.bind_address = "127.0.0.1";
  cfg.bind_port = port;
  cfg.recv_timeout_ms = 200;  // wide window: the loop is inside recv() at Stop()
  rtc::Transceiver<FakeCodec> rx(std::make_unique<rtc::UdpTransport>(cfg));

  ASSERT_TRUE(rx.StartRecv());
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  rx.Stop();
  ASSERT_TRUE(rx.StartRecv()) << "restart right after Stop() could not reopen the port";
  EXPECT_TRUE(rx.IsRunning());

  rtc::UdpSocket sender;
  ASSERT_TRUE(sender.Connect("127.0.0.1", port));
  const FakePacket pkt{.sequence = 7, .payload = 70};
  std::array<uint8_t, sizeof(FakePacket)> buf{};
  std::memcpy(buf.data(), &pkt, sizeof(FakePacket));
  ASSERT_EQ(sender.Send(buf), static_cast<ssize_t>(sizeof(FakePacket)));
  EXPECT_TRUE(
      rtc::testing::WaitUntil([&] { return rx.recv_count() >= 1; }, kPollDeadline, kPollInterval))
      << "the restarted loop received nothing";
  rx.Stop();
}

// A transport whose first-generation Recv() parks on a gate — after the loop's
// stop check, where a real socket would next read fd_ — and then records
// whether it sees a newer generation than the one it started on, and whether
// Close() ran while a Recv() was still inside the transport.
class GatedTransport : public rtc::TransportInterface {
 public:
  std::atomic<int> opens{0};
  std::atomic<bool> parked{false};
  std::atomic<int> stale_reads{0};
  std::atomic<int> recv_in_flight{0};
  std::atomic<int> closes_during_recv{0};

  bool Open() override {
    opens.fetch_add(1);
    open_ = true;
    return true;
  }

  void Close() noexcept override {
    if (recv_in_flight.load() > 0) {
      closes_during_recv.fetch_add(1);
    }
    open_ = false;
  }

  ssize_t Send(std::span<const uint8_t> /*data*/) noexcept override { return 0; }

  ssize_t Recv(std::span<uint8_t> /*buffer*/) noexcept override {
    recv_in_flight.fetch_add(1);
    thread_local int my_generation = 0;
    if (my_generation == 0) {
      my_generation = opens.load();
    }
    if (my_generation == 1) {
      std::unique_lock lock(gate_mutex_);
      if (!released_) {
        parked = true;
        gate_cv_.wait(lock, [&] { return released_; });
      }
    }
    if (opens.load() != my_generation) {
      stale_reads.fetch_add(1);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    recv_in_flight.fetch_sub(1);
    return -1;
  }

  void Release() {
    {
      std::lock_guard lock(gate_mutex_);
      released_ = true;
    }
    gate_cv_.notify_all();
  }

  void SetRecvTimeout(int /*timeout_ms*/) noexcept override {}

  void SetRecvBufferSize(int /*size*/) noexcept override {}

  [[nodiscard]] bool is_open() const noexcept override { return open_; }

 private:
  std::atomic<bool> open_{false};
  std::mutex gate_mutex_;
  std::condition_variable gate_cv_;
  bool released_{false};
};

rtc::ThreadConfig GateTestThreadConfig() {
  rtc::ThreadConfig thread_cfg{};
  thread_cfg.cpu_core = -1;
  thread_cfg.sched_policy = SCHED_OTHER;
  thread_cfg.name = "xcvr_gate_test";
  return thread_cfg;
}

// Opens the gate once the transport has been opened `opens` times, or after
// `budget` when nothing will reopen it (Stop() and StartRecv() wait for the
// parked loop first).
std::thread ReleaseGateAfter(GatedTransport& transport, int opens,
                             std::chrono::milliseconds budget) {
  return std::thread([&transport, opens, budget] {
    const auto deadline = std::chrono::steady_clock::now() + budget;
    while (transport.opens.load() < opens && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    transport.Release();
  });
}

// ── Transceiver: Stop() closes only after the loop has left Recv() ──────────
// Close() does not wake a blocked recv, so a Stop() that closed without
// joining left the loop to call recv on a descriptor the process may already
// have handed to someone else. The loop is held inside Recv(); Stop() must
// wait for it before it closes.
TEST(TransceiverTest, StopClosesOnlyAfterTheLoopLeftRecv) {
  auto owned = std::make_unique<GatedTransport>();
  GatedTransport* const transport = owned.get();
  rtc::Transceiver<FakeCodec> rx(std::move(owned), GateTestThreadConfig());

  ASSERT_TRUE(rx.StartRecv());
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return transport->parked.load(); }));
  std::thread releaser = ReleaseGateAfter(*transport, 2, std::chrono::milliseconds(100));
  rx.Stop();
  releaser.join();

  EXPECT_FALSE(rx.IsRunning());
  EXPECT_FALSE(transport->is_open());
  EXPECT_EQ(transport->closes_during_recv.load(), 0) << "Close() ran while the loop was in Recv()";
}

// ── Transceiver: a stopped loop never reads the reopened transport ──────────
// The stopped loop is held inside Recv() past its stop check. If it were still
// there when the transport reopened, it would wake on the new generation and
// read (decode, call back) alongside the new loop. Stop() and StartRecv() both
// wait for it, so the gate opens on its 200 ms budget.
TEST(TransceiverTest, AStoppedLoopNeverReadsTheReopenedTransport) {
  auto owned = std::make_unique<GatedTransport>();
  GatedTransport* const transport = owned.get();
  rtc::Transceiver<FakeCodec> rx(std::move(owned), GateTestThreadConfig());

  ASSERT_TRUE(rx.StartRecv());
  ASSERT_TRUE(rtc::testing::WaitUntil([&] { return transport->parked.load(); }));
  std::thread releaser = ReleaseGateAfter(*transport, 2, std::chrono::milliseconds(200));
  rx.Stop();
  const bool restarted = rx.StartRecv();
  releaser.join();
  rx.Stop();

  EXPECT_TRUE(restarted);
  EXPECT_EQ(transport->stale_reads.load(), 0) << "the stopped loop read the reopened transport";
}

// ── Transceiver: SetCallback() is refused while the loop runs ───────────────
// The loop calls callback_ without a lock; replacing it under the loop is a
// data race. Refused while running, accepted again once Stop() has returned.
TEST(TransceiverTest, SetCallbackIsRefusedWhileTheLoopRuns) {
  auto owned = std::make_unique<GatedTransport>();
  GatedTransport* const transport = owned.get();
  transport->Release();  // never park: this case only needs a running loop
  rtc::Transceiver<FakeCodec> rx(std::move(owned), GateTestThreadConfig());

  EXPECT_TRUE(rx.SetCallback([](const FakePacket&) {}));
  ASSERT_TRUE(rx.StartRecv());
  EXPECT_FALSE(rx.SetCallback([](const FakePacket&) {}));
  rx.Stop();
  EXPECT_TRUE(rx.SetCallback([](const FakePacket&) {}));
}

}  // namespace

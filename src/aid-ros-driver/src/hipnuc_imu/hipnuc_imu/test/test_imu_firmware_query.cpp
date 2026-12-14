// Copyright 2026 Sflare. All rights reserved.
//
// Offline concurrency/lifecycle test for the IMU firmware query.
//
// This covers the actual transaction and the actual parser used by the node,
// not just SerialLink: a device that answers, a device that disappears in the
// middle of the query, a silent device, and a shutdown that arrives while the
// query is in flight. Everything runs against a pty.

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <poll.h>
#include <pty.h>
#include <string>
#include <thread>
#include <unistd.h>

#include "hipnuc_imu/at_query.hpp"
#include "hipnuc_imu/firmware_transaction.hpp"
#include "hipnuc_imu/serial_link.hpp"

namespace
{

int g_failures = 0;

void check(bool cond, const std::string & what)
{
  if (!cond) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  } else {
    std::printf("ok  : %s\n", what.c_str());
  }
}

struct Pty
{
  int master{-1};
  int slave{-1};
  std::string path;

  bool open()
  {
    char name[256] = {0};
    if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) {
      return false;
    }
    path = name;
    return true;
  }

  void close_master()
  {
    if (master >= 0) {
      ::close(master);
      master = -1;
    }
  }

  void close_all()
  {
    if (slave >= 0) {
      ::close(slave);
      slave = -1;
    }
    close_master();
  }
};

hipnuc_driver::SerialLinkConfig config_for(const Pty & pty, int initial_ms = 10, int max_ms = 40)
{
  hipnuc_driver::SerialLinkConfig cfg;
  cfg.device = pty.path;
  cfg.baud = 115200;
  cfg.retry_initial_ms = initial_ms;
  cfg.retry_max_ms = max_ms;
  return cfg;
}

// Mirrors what the node's read pump does: poll, read, feed the parser.
std::function<bool()> make_pump(hipnuc_driver::SerialLink & link, hipnuc_driver::AtQuery & query)
{
  return [&link, &query]() {
           if (!link.connected()) {
             return false;
           }
           struct pollfd p;
           p.fd = link.fd();
           p.events = POLLIN;
           p.revents = 0;
           const int r = ::poll(&p, 1, 50);
           if (r == 0) {
             return true;
           }
           if (r < 0) {
             if (errno == EINTR) {
               return true;
             }
             link.mark_broken("poll failed");
             return false;
           }
           if ((p.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
             link.mark_broken("hangup");
             return false;
           }
           uint8_t buf[256];
           const ssize_t n = ::read(link.fd(), buf, sizeof(buf));
           if (n <= 0) {
             return n == 0;
           }
           for (ssize_t i = 0; i < n; ++i) {
             query.feed(buf[i]);
           }
           return true;
         };
}

// 1. Parser contract on its own.
void test_at_query_parsing()
{
  hipnuc_driver::AtQuery q;
  q.begin();
  for (char c : std::string(">")) {
    q.feed(static_cast<uint8_t>(c));
  }
  for (char c : std::string("\r\n")) {
    q.feed(static_cast<uint8_t>(c));
  }
  check(!q.done(), "prompt-only line does not finish the query");
  check(q.text().empty(), "prompt is not collected as response text");

  for (char c : std::string("*VER=1.2.3\r\n")) {
    q.feed(static_cast<uint8_t>(c));
  }
  check(!q.done(), "text line does not finish the query");
  check(q.text().find("VER=1.2.3") != std::string::npos, "response text captured");

  for (char c : std::string("OK\r\n")) {
    q.feed(static_cast<uint8_t>(c));
  }
  check(q.done(), "OK terminates the query");

  q.end();
  check(!q.active(), "end() closes the window");
}

// 2. Happy path: the device answers AT+INFO.
void test_transaction_success()
{
  Pty pty;
  check(pty.open(), "openpty");
  hipnuc_driver::SerialLink link(config_for(pty));
  check(link.try_open(), "open the pty through SerialLink");

  std::atomic<bool> stop{false};
  hipnuc_driver::AtQuery query;

  std::thread responder([&pty]() {
    std::string seen;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      struct pollfd p;
      p.fd = pty.master;
      p.events = POLLIN;
      p.revents = 0;
      const int r = ::poll(&p, 1, 50);
      if (r <= 0) {
        continue;
      }
      char buf[64];
      const ssize_t n = ::read(pty.master, buf, sizeof(buf));
      if (n <= 0) {
        break;
      }
      seen.append(buf, static_cast<size_t>(n));
      if (seen.find("AT+INFO") != std::string::npos) {
        const char * reply = "*VER=1.2.3\r\nOK\r\n";
        (void)::write(pty.master, reply, std::strlen(reply));
        break;
      }
    }
  });

  const auto result = hipnuc_driver::run_firmware_transaction(
    link, query, stop, make_pump(link, query), 2000);

  if (responder.joinable()) {
    responder.join();
  }

  check(result.ok, "transaction succeeds when the device answers");
  check(result.text.find("VER=1.2.3") != std::string::npos,
    "response text is propagated");

  pty.close_all();
}

// 3. The device disappears in the middle of the query: the transaction must
//    fail closed and must not hang.
void test_transaction_device_vanishes()
{
  Pty pty;
  check(pty.open(), "openpty");
  hipnuc_driver::SerialLink link(config_for(pty));
  check(link.try_open(), "open the pty");

  std::atomic<bool> stop{false};
  hipnuc_driver::AtQuery query;

  std::thread killer([&pty]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    pty.close_master();          // unplug
  });

  const auto begin = std::chrono::steady_clock::now();
  const auto result = hipnuc_driver::run_firmware_transaction(
    link, query, stop, make_pump(link, query), 2000);
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - begin).count();

  if (killer.joinable()) {
    killer.join();
  }

  check(!result.ok, "an unplugged device fails the query");
  check(!link.connected(), "the link is marked broken, so the resume command is skipped");
  check(elapsed < 3000, "the transaction returns promptly after the unplug");
  std::printf("      returned in %lld ms\n", static_cast<long long>(elapsed));

  pty.close_all();
}

// 4. A silent device must time out rather than block forever.
void test_transaction_timeout()
{
  Pty pty;
  check(pty.open(), "openpty");
  hipnuc_driver::SerialLink link(config_for(pty));
  check(link.try_open(), "open the pty");

  std::atomic<bool> stop{false};
  hipnuc_driver::AtQuery query;

  const auto begin = std::chrono::steady_clock::now();
  const auto result = hipnuc_driver::run_firmware_transaction(
    link, query, stop, make_pump(link, query), 300);
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - begin).count();

  check(!result.ok, "silent device times out");
  check(elapsed >= 250 && elapsed < 2000, "timeout fires near the requested budget");
  std::printf("      returned in %lld ms\n", static_cast<long long>(elapsed));

  pty.close_all();
}

// 5. Shutdown while the query is in flight must abort quickly.
void test_transaction_aborts_on_stop()
{
  Pty pty;
  check(pty.open(), "openpty");
  hipnuc_driver::SerialLink link(config_for(pty));
  check(link.try_open(), "open the pty");

  std::atomic<bool> stop{false};
  hipnuc_driver::AtQuery query;

  std::thread stopper([&stop]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    stop.store(true);
    });

  const auto begin = std::chrono::steady_clock::now();
  const auto result = hipnuc_driver::run_firmware_transaction(
    link, query, stop, make_pump(link, query), 5000);
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - begin).count();

  if (stopper.joinable()) {
    stopper.join();
  }

  check(!result.ok, "a stopped query reports failure");
  check(elapsed < 1500, "the transaction aborts within one poll period of the stop");
  std::printf("      returned in %lld ms\n", static_cast<long long>(elapsed));

  pty.close_all();
}

// 6. A query started while the link is down must be refused, not attempted.
void test_transaction_refuses_without_link()
{
  Pty pty;
  check(pty.open(), "openpty");
  hipnuc_driver::SerialLink link(config_for(pty));
  // deliberately never opened

  std::atomic<bool> stop{false};
  hipnuc_driver::AtQuery query;
  const auto result = hipnuc_driver::run_firmware_transaction(
    link, query, stop, make_pump(link, query), 100);

  check(!result.ok, "no link means no query");
  check(result.text.find("link down") != std::string::npos, "reason is explicit");

  pty.close_all();
}

// 7. Repeated begin/end cycles must not leak parser state across queries.
void test_parser_reuse()
{
  hipnuc_driver::AtQuery q;
  q.begin();
  for (char c : std::string("first\r\nOK\r\n")) {
    q.feed(static_cast<uint8_t>(c));
  }
  check(q.done(), "first query done");
  q.end();

  q.begin();
  check(!q.done(), "second query starts clean");
  check(q.text().empty(), "second query has no leftover text");
  for (char c : std::string("second\r\n")) {
    q.feed(static_cast<uint8_t>(c));
  }
  check(!q.done(), "second query not done before OK");
  check(q.text().find("first") == std::string::npos, "no bleed-through");
  for (char c : std::string("OK\r\n")) {
    q.feed(static_cast<uint8_t>(c));
  }
  check(q.done(), "second query done");
  q.end();
}

}  // namespace

int main()
{
  test_at_query_parsing();
  test_transaction_success();
  test_transaction_device_vanishes();
  test_transaction_timeout();
  test_transaction_aborts_on_stop();
  test_transaction_refuses_without_link();
  test_parser_reuse();

  if (g_failures != 0) {
    std::printf("\n%d assertion(s) FAILED\n", g_failures);
    return 1;
  }
  std::printf("\nall imu firmware query assertions passed\n");
  return 0;
}

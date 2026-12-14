#include "hipnuc_imu/firmware_transaction.hpp"
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cstring>
#include <iostream>
#include <pty.h>
#include <thread>
#include <unistd.h>

static int fault = 0;
static std::atomic<bool> stop{false};
extern "C" ssize_t __real_write(int, const void *, size_t);
extern "C" ssize_t __real_read(int, void *, size_t);
extern "C" ssize_t __wrap_write(int fd, const void *p, size_t n) {
  if (fault == 4) {return 0;}
  if (fault == 1 || (fault == 3 && n == 11 &&
      std::memcmp(p, "AT+EOUT=1\r\n", 11) == 0)) {
    errno = fault == 1 ? EAGAIN : EIO; return -1;
  }
  return __real_write(fd, p, n);
}
extern "C" ssize_t __wrap_read(int fd, void *p, size_t n) {
  if (fault == 2 && !stop.load()) {
    static_cast<char *>(p)[0] = 'x'; return 1;
  }
  return __real_read(fd, p, n);
}
int main() {
  int failures = 0;
  for (fault = 1; fault <= 4; ++fault) {
    int master, slave; char path[256];
    if (openpty(&master, &slave, path, nullptr, nullptr)) return 2;
    hipnuc_driver::SerialLinkConfig cfg; cfg.device = path;
    hipnuc_driver::SerialLink link(cfg);
    if (!link.try_open()) return 2;
    hipnuc_driver::AtQuery query;
    stop.store(false);
    std::thread cancel([] {
      std::this_thread::sleep_for(std::chrono::milliseconds(600)); stop.store(true);
    });
    auto begin = std::chrono::steady_clock::now();
    auto result = hipnuc_driver::run_firmware_transaction(link, query, stop, [&] {
      query.feed('O'); query.feed('K'); query.feed('\r'); query.feed('\n'); return true;
    }, 100, 5);
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - begin).count();
    bool ok = !result.ok && !link.connected() && elapsed < 400;
    std::cout << "fault=" << fault << " ok=" << ok << " elapsed_ms=" << elapsed
              << " result=" << result.ok << " connected=" << link.connected() << std::endl;
    failures += !ok;
    cancel.join(); close(master); close(slave);
  }
  return failures ? 1 : 0;
}

// Isolated regression test: P1-4 map_save_transaction.hpp commit & rollback
// - Normal 3-file commit succeeds, writes final files, cleans up staging
// - Injected partial link() failure (2nd or 3rd file) rolls back already-linked
//   files via unlink() leaving zero partial target files behind.
//
// Build & run: tests/regression/run_tests.sh
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace {
int g_fail_link_on_call = 0;  // 0 = disabled, N = fail N-th link() call
int g_link_calls = 0;
int g_injected_errno = EEXIST;
}  // namespace

extern "C" int link(const char *oldpath, const char *newpath) {
  ++g_link_calls;
  if (g_fail_link_on_call > 0 && g_link_calls == g_fail_link_on_call) {
    errno = g_injected_errno;
    return -1;
  }
  using LinkFn = int (*)(const char *, const char *);
  static LinkFn real_link = reinterpret_cast<LinkFn>(dlsym(RTLD_NEXT, "link"));
  if (!real_link) {
    errno = ENOSYS;
    return -1;
  }
  return real_link(oldpath, newpath);
}

#include "robot_bringup/map_save_transaction.hpp"

namespace {

int g_failures = 0;

void Check(bool condition, const std::string &what) {
  if (condition) {
    std::printf("  PASS  %s\n", what.c_str());
  } else {
    std::printf("  FAIL  %s\n", what.c_str());
    ++g_failures;
  }
}

void WriteFile(const std::string &path, const std::string &content) {
  std::ofstream out(path, std::ios::binary);
  out << content;
}

void WriteStagedThreeFiles(const robot_bringup::MapSaveTransaction &tx) {
  WriteFile(tx.staged_stem() + ".pbstream", "pbstream-payload");
  WriteFile(tx.staged_stem() + ".pgm", "P5\n2 2\n255\n\x00\xff\xff\x00");
  WriteFile(tx.staged_stem() + ".yaml", "image: test.pgm\nresolution: 0.05\n");
}

}  // namespace

int main() {
  namespace fs = std::filesystem;
  std::printf("map save transaction\n");

  char dir_template[] = "/tmp/haier-map-tx-XXXXXX";
  char *raw_home = ::mkdtemp(dir_template);
  if (raw_home == nullptr) {
    std::perror("mkdtemp");
    return 1;
  }
  const fs::path home(raw_home);
  const fs::path maps_dir = home / "maps";
  fs::create_directories(maps_dir);

  // 1. Normal 3-file commit succeeds and cleans up staging on destruction.
  {
    g_fail_link_on_call = 0;
    g_link_calls = 0;
    std::string staged_dir;
    {
      robot_bringup::MapSaveTransaction tx(home.string(), "/maps/office_floor1");
      WriteStagedThreeFiles(tx);
      staged_dir = fs::path(tx.staged_stem()).parent_path().string();
      tx.Commit();
    }
    Check(fs::exists(maps_dir / "office_floor1.pbstream") &&
              fs::exists(maps_dir / "office_floor1.pgm") &&
              fs::exists(maps_dir / "office_floor1.yaml"),
          "normal 3-file Commit publishes .pbstream, .pgm, and .yaml");
    Check(!fs::exists(staged_dir),
          "committed transaction removes staging directory on destruction");
  }

  // 2. Partial link() failure on 2nd file (.pgm) rolls back 1st file (.pbstream).
  {
    g_link_calls = 0;
    g_fail_link_on_call = 2;
    g_injected_errno = EEXIST;
    bool threw = false;
    std::string staged_dir;
    try {
      robot_bringup::MapSaveTransaction tx(home.string(), "/maps/partial_fail_2");
      WriteStagedThreeFiles(tx);
      staged_dir = fs::path(tx.staged_stem()).parent_path().string();
      tx.Commit();
    } catch (const std::runtime_error &) {
      threw = true;
    }
    g_fail_link_on_call = 0;
    Check(threw, "2nd link() failure throws runtime_error");
    Check(!fs::exists(maps_dir / "partial_fail_2.pbstream") &&
              !fs::exists(maps_dir / "partial_fail_2.pgm") &&
              !fs::exists(maps_dir / "partial_fail_2.yaml"),
          "2nd link() failure rolls back .pbstream leaving zero partial target files");
    Check(fs::exists(staged_dir),
          "failed transaction retains staging artifacts for inspection");
  }

  // 3. Partial link() failure on 3rd file (.yaml) rolls back both .pbstream and .pgm.
  {
    g_link_calls = 0;
    g_fail_link_on_call = 3;
    g_injected_errno = EEXIST;
    bool threw = false;
    try {
      robot_bringup::MapSaveTransaction tx(home.string(), "/maps/partial_fail_3");
      WriteStagedThreeFiles(tx);
      tx.Commit();
    } catch (const std::runtime_error &) {
      threw = true;
    }
    g_fail_link_on_call = 0;
    Check(threw, "3rd link() failure throws runtime_error");
    Check(!fs::exists(maps_dir / "partial_fail_3.pbstream") &&
              !fs::exists(maps_dir / "partial_fail_3.pgm") &&
              !fs::exists(maps_dir / "partial_fail_3.yaml"),
          "3rd link() failure rolls back .pbstream and .pgm leaving zero partial target files");
  }

  // 4. Existing final file is refused before any link() is attempted.
  {
    g_link_calls = 0;
    g_fail_link_on_call = 0;
    bool threw = false;
    try {
      robot_bringup::MapSaveTransaction tx(home.string(), "/maps/office_floor1");
    } catch (const std::runtime_error &) {
      threw = true;
    }
    Check(threw && g_link_calls == 0,
          "existing final map is refused without touching link()");
  }

  std::error_code ec;
  fs::remove_all(home, ec);

  std::printf("map save transaction: %s (%d failure(s))\n",
              g_failures == 0 ? "PASS" : "FAIL", g_failures);
  return g_failures == 0 ? 0 : 1;
}

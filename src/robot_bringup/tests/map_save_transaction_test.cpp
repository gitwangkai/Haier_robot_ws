#include "robot_bringup/map_save_transaction.hpp"
#include <fstream>
#include <iostream>
#include <functional>

namespace fs = std::filesystem;
using robot_bringup::MapSaveTransaction;

void Require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
void Throws(const std::function<void()> &action) {
  bool rejected = false;
  try { action(); } catch (const std::exception &) { rejected = true; }
  Require(rejected, "expected rejection");
}
void Write(const std::string &path, const std::string &value = "test-data") {
  std::ofstream file(path);
  file.exceptions(std::ios::failbit | std::ios::badbit);
  file << value;
}
std::string Read(const std::string &path) {
  std::ifstream file(path);
  return std::string(std::istreambuf_iterator<char>(file), {});
}
void Populate(MapSaveTransaction &save) {
  for (auto extension : {".pbstream", ".pgm", ".yaml"}) Write(save.staged_stem() + extension);
}

int main() {
  char pattern[] = "/tmp/map-save-tests-XXXXXX";
  const char *temp = ::mkdtemp(pattern);
  Require(temp != nullptr, "cannot create temporary fixture");
  const std::string home(temp);
  fs::create_directory(home + "/maps");
  try {
    for (const auto *invalid : {"x", "/maps/../x", "/maps/x.yaml", "/maps/-x", "/maps/", "/maps/a/b"}) {
      Throws([&] { MapSaveTransaction save(home, invalid); });
    }
    Write(home + "/maps/existing.pbstream", "ORIGINAL");
    Throws([&] { MapSaveTransaction save(home, "/maps/existing"); });
    Require(Read(home + "/maps/existing.pbstream") == "ORIGINAL", "existing file changed");
    fs::create_symlink("missing-target", home + "/maps/dangling.yaml");
    Throws([&] { MapSaveTransaction save(home, "/maps/dangling"); });
    Require(fs::is_symlink(fs::symlink_status(home + "/maps/dangling.yaml")), "symlink replaced");

    std::string staged;
    {
      MapSaveTransaction save(home, "/maps/new_map");
      staged = save.staged_stem();
      Throws([&] { MapSaveTransaction other(home, "/maps/other_map"); });
      Write(staged + ".pbstream");
      Throws([&] { save.Commit(); });
      Require(!fs::exists(save.final_stem() + ".pbstream"), "partial data prematurely published");
    }
    Require(fs::exists(staged + ".pbstream"), "failed save artifacts lost");

    {
      MapSaveTransaction save(home, "/maps/race");
      Populate(save);
      Write(save.final_stem() + ".pgm", "OTHER-WRITER");
      Throws([&] { save.Commit(); });
      Require(Read(save.final_stem() + ".pgm") == "OTHER-WRITER", "racing writer overwritten");
    }
    {
      MapSaveTransaction save(home, "/maps/empty");
      Populate(save);
      Write(save.staged_stem() + ".pgm", "");
      Throws([&] { save.Commit(); });
    }
    {
      MapSaveTransaction save(home, "/maps/success");
      staged = save.staged_stem();
      Populate(save);
      save.Commit();
      for (auto extension : {".pbstream", ".pgm", ".yaml"}) {
        Require(Read(save.final_stem() + extension) == "test-data", "publication mismatch");
      }
    }
    Require(!fs::exists(fs::path(staged).parent_path()), "successful staging not cleaned");
    Throws([&] { MapSaveTransaction save(home, "/maps/success"); });
    std::cout << "PASS: invalid paths, existing files, symlinks, contention, retained failures, race, empty file, publication\n";
  } catch (...) {
    fs::remove_all(home);  // Only this temporary fixture, never robot map paths.
    throw;
  }
  fs::remove_all(home);
}

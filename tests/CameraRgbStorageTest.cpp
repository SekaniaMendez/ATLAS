#include "StorageTestSupport.hpp"
#include "CameraPreviewArchive.hpp"
#include "DirectionalMapView.hpp"
#include <sqlite3.h>
#include <algorithm>
#include <iostream>
#include <tuple>
#include <unordered_map>
#if defined(__unix__) || defined(__APPLE__)
#include <sys/wait.h>
#include <unistd.h>
#endif

using namespace atlas::slam;
namespace {
std::string query(const std::filesystem::path& path, const char* sql) {
  sqlite3* database = nullptr;
  REQUIRE(sqlite3_open_v2(path.string().c_str(), &database, SQLITE_OPEN_READONLY, nullptr) == SQLITE_OK);
  sqlite3_stmt* statement = nullptr;
  REQUIRE(sqlite3_prepare_v2(database, sql, -1, &statement, nullptr) == SQLITE_OK);
  REQUIRE(sqlite3_step(statement) == SQLITE_ROW);
  const auto* value = sqlite3_column_text(statement, 0);
  const std::string result = value ? reinterpret_cast<const char*>(value) : "";
  sqlite3_finalize(statement); sqlite3_close(database);
  return result;
}
void more_than_250k() {
  TempDirectory directory;
  const auto path = directory.path / "rgb.sqlite";
  constexpr size_t side = 512, total = side * side;
  SparseVoxelMap canvas({.voxel_size_m = .03125, .max_samples_per_voxel = 1});
  std::vector<MapPoint> points;
  std::vector<ProjectedCameraColor> colors;
  points.reserve(total); colors.reserve(total);
  for (size_t y = 0; y < side; ++y) for (size_t x = 0; x < side; ++x) {
    // 20 m by 20 m: 400 m², 262,144 spatially distinct real database entries.
    MapPoint point{.x_m = (double(x) + .5) * 20 / side, .y_m = (double(y) + .5) * 20 / side, .z_m = .01};
    REQUIRE(canvas.insert(point) == VoxelInsertResult::Inserted);
    colors.push_back({.point_index = points.size(), .rgb = {uint8_t(x), uint8_t(y), 0},
                      .camera_timestamp_ns = UINT64_MAX, .point_timestamp_ns = 123456789});
    points.push_back(point);
  }
  REQUIRE(canvas.voxel_count() == total);
  CameraPreviewCache display(300'000);
  display.update(canvas, points, colors);
  REQUIRE(display.size() == total && display.dropped_updates() == 0);
  CameraPreviewCache bounded(1);
  bounded.update(canvas, points, colors);
  REQUIRE(bounded.size() == 1 && bounded.dropped_updates() == total - 1);
  {
    CameraRgbArchive archive(path);
    const auto write_start = std::chrono::steady_clock::now();
    archive.update(canvas, points, colors);
    const auto write_end = std::chrono::steady_clock::now();
    REQUIRE(archive.healthy() && archive.size() == total);
    REQUIRE(archive.page_cache_bytes() < 12 * 1024 * 1024);
    const MapPoint uncolored{.x_m = 25, .y_m = 0, .z_m = 0};
    canvas.insert(uncolored);
    REQUIRE(archive.count(canvas, true) == total + 1 && archive.count(canvas, false) == total);
    size_t full = 0, valid = 0, black = 0, gray = 0;
    const auto stream_start = std::chrono::steady_clock::now();
    archive.for_each(canvas, true, [&](const MapPoint& point) {
      ++full;
      if (point.has_color) { ++valid; if (point.rgb == std::array<uint8_t, 3>{0, 0, 0}) ++black; }
      else { ++gray; REQUIRE(point.rgb == std::array<uint8_t, 3>{140, 140, 140}); }
    });
    const auto stream_end = std::chrono::steady_clock::now();
    REQUIRE(full == total + 1 && valid == total && black > 0 && gray == 1);
    // TTL clearing of the independent display cache never clears archive data.
    display.clear();
    REQUIRE(archive.size() == total && display.size() == 0);
    auto recolored = points[0]; recolored.has_color = false;
    archive.apply(canvas, std::span(&recolored, 1));
    REQUIRE(recolored.has_color && recolored.rgb == std::array<uint8_t, 3>{0, 0, 0});
    auto moved = points[1]; moved.x_m += .001;
    canvas.insert(moved);
    REQUIRE(canvas.erase(*canvas.voxel_key_for(points[2])));
    archive.prune(canvas);
    REQUIRE(archive.size() == total - 2);
    auto stale = points[1]; archive.apply(canvas, std::span(&stale, 1)); REQUIRE(!stale.has_color);
    archive.update(canvas, std::span(&moved, 1), std::array{ProjectedCameraColor{.point_index = 0, .rgb = {7, 8, 9}}});
    REQUIRE(archive.size() == total - 1);
    // Pruning again at the same revision is a no-op, not a full-archive scan.
    for (int i = 0; i < 50; ++i) archive.prune(canvas);
    archive.checkpoint();
    REQUIRE(query(path, "SELECT colors FROM counts") == std::to_string(total - 1));
    REQUIRE(query(path, "SELECT hex(camera_timestamp_ns) FROM rgb_colors WHERE kx=0 AND ky=0 AND kz=0") == "FFFFFFFFFFFFFFFF");
    REQUIRE(query(path, "PRAGMA integrity_check") == "ok");
    std::cout << "400m2 fixture: " << total << " colored voxels, SQLite cache "
              << archive.page_cache_bytes() << " bytes; write "
              << std::chrono::duration_cast<std::chrono::milliseconds>(write_end - write_start).count()
              << " ms, full stream "
              << std::chrono::duration_cast<std::chrono::milliseconds>(stream_end - stream_start).count()
              << " ms; no full RGB vector\n";
  }
  REQUIRE(query(path, "SELECT colors FROM counts") == std::to_string(total - 1));
  rejects([&] { CameraRgbArchive existing(path); });
}

void directional_exports_match_snapshot() {
  SparseVoxelMap canvas({.voxel_size_m = 1, .max_samples_per_voxel = 1});
  DirectionalMapView coverage(true);
  // One hidden block and one mixed block, spanning positive and negative keys.
  const std::array points{
      MapPoint{.x_m = 10.5}, MapPoint{.x_m = 2.5}, MapPoint{.x_m = -8.5},
      MapPoint{.x_m = 1.5, .observation_timestamp_ns = 123}, MapPoint{.x_m = 3.5}};
  for (const auto& point : points) canvas.insert(point);
  coverage.observe(canvas, std::span(points).subspan(2));
  CameraRgbArchive archive;
  archive.update(canvas, points,
      std::array{ProjectedCameraColor{.point_index = 0, .rgb = {1, 2, 3}},
                 ProjectedCameraColor{.point_index = 1, .rgb = {4, 5, 6}},
                 ProjectedCameraColor{.point_index = 2, .rgb = {7, 8, 9}},
                 ProjectedCameraColor{.point_index = 3, .rgb = {0, 0, 0}}});

  const auto rows = [&](const SparseVoxelMap& map, bool full, const DirectionalMapView* view) {
    std::vector<std::tuple<double, double, double, uint8_t, std::array<uint8_t, 3>, bool, uint64_t>> result;
    archive.for_each(map, full, [&](const MapPoint& p) {
      result.emplace_back(p.x_m, p.y_m, p.z_m, p.reflectivity, p.rgb, p.has_color, p.observation_timestamp_ns);
    }, view);
    return result;
  };
  const auto snapshot = coverage.snapshot(canvas);
  for (const bool full : {false, true}) {
    auto streamed = rows(canvas, full, &coverage);
    REQUIRE(streamed.size() == (full ? 3 : 2));
    if (full) {
      size_t index = 0;
      coverage.for_each(canvas, [&](const MapPoint& p) {
        REQUIRE(std::get<0>(streamed.at(index++)) == p.x_m);
      });
      REQUIRE(index == streamed.size());
    }
    // A snapshot is a different map with its own block iteration order.
    auto copied = rows(snapshot, full, nullptr);
    std::sort(streamed.begin(), streamed.end());
    std::sort(copied.begin(), copied.end());
    REQUIRE(streamed == copied);
  }
  REQUIRE(archive.size() == 4); // Hidden valid colors are still in the archive.
}

// A real SQLite VFS fault, not a fake archive implementation: force an I/O
// write to report disk-full and verify failure is sticky and export refuses it.
struct WrappedFile { const sqlite3_io_methods* original; sqlite3_io_methods* wrapped; };
std::unordered_map<sqlite3_file*, WrappedFile> files;
bool fail_writes = false;
sqlite3_vfs* original_vfs = nullptr;
int faulty_write(sqlite3_file* file, const void* bytes, int count, sqlite3_int64 offset) {
  return fail_writes ? SQLITE_FULL : files.at(file).original->xWrite(file, bytes, count, offset);
}
int wrapped_close(sqlite3_file* file) {
  const auto record = files.at(file);
  const int result = record.original->xClose(file);
  files.erase(file); delete record.wrapped;
  return result;
}
int wrapped_open(sqlite3_vfs*, const char* name, sqlite3_file* file, int flags, int* output) {
  const int result = original_vfs->xOpen(original_vfs, name, file, flags, output);
  if (result == SQLITE_OK) {
    auto* methods = new sqlite3_io_methods(*file->pMethods);
    files[file] = {file->pMethods, methods};
    methods->xWrite = faulty_write; methods->xClose = wrapped_close; file->pMethods = methods;
  }
  return result;
}
void disk_failure_is_explicit() {
  TempDirectory directory;
  original_vfs = sqlite3_vfs_find(nullptr);
  REQUIRE(original_vfs);
  sqlite3_vfs vfs = *original_vfs;
  vfs.zName = "atlas_rgb_fault_test"; vfs.xOpen = wrapped_open;
  REQUIRE(sqlite3_vfs_register(&vfs, 1) == SQLITE_OK);
  try {
    SparseVoxelMap canvas;
    std::array points{MapPoint{.x_m = 1}, MapPoint{.x_m = 2}};
    for (const auto& point : points) canvas.insert(point);
    CameraRgbArchive archive(directory.path / "failure.sqlite");
    archive.update(canvas, points, std::array{ProjectedCameraColor{.point_index = 0, .rgb = {0, 0, 0}}});
    REQUIRE(archive.size() == 1);
    fail_writes = true;
    rejects([&] { archive.update(canvas, points, std::array{ProjectedCameraColor{.point_index = 1, .rgb = {1, 2, 3}}}); });
    fail_writes = false;
    REQUIRE(!archive.healthy() && !archive.last_error().empty());
    rejects([&] { archive.for_each(canvas, true, [](const auto&) {}); });
    rejects([&] { archive.checkpoint(); });
  } catch (...) {
    fail_writes = false; sqlite3_vfs_unregister(&vfs); sqlite3_vfs_register(original_vfs, 1); throw;
  }
  sqlite3_vfs_unregister(&vfs); sqlite3_vfs_register(original_vfs, 1);
  REQUIRE(files.empty());
}
void committed_recovery() {
#if defined(__unix__) || defined(__APPLE__)
  TempDirectory directory;
  const auto path = directory.path / "recovery.sqlite";
  const auto child = ::fork();
  REQUIRE(child >= 0);
  if (!child) {
    try {
      SparseVoxelMap canvas;
      const std::array points{MapPoint{.x_m = 1}}; canvas.insert(points[0]);
      CameraRgbArchive archive(path);
      archive.update(canvas, points, std::array{ProjectedCameraColor{.point_index = 0, .rgb = {2, 3, 4}}});
      ::_exit(0); // Simulate process loss without C++/SQLite clean shutdown.
    } catch (...) { ::_exit(1); }
  }
  int status = 0; REQUIRE(::waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0);
  REQUIRE(query(path, "SELECT colors FROM counts") == "1");
  REQUIRE(query(path, "PRAGMA integrity_check") == "ok");
#endif
}
}
int main() {
  try { directional_exports_match_snapshot(); more_than_250k(); disk_failure_is_explicit(); committed_recovery(); }
  catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
  std::cout << "RGB archive tests passed: >250k, 400m2, full validity stream, edits/deletions, durable commit, disk-full failure\n";
}

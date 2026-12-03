#include "CameraPreviewArchive.hpp"
#include "DirectionalMapView.hpp"
#include <sqlite3.h>
#include <algorithm>
#include <array>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

namespace atlas::slam {
namespace {
bool same_point(const MapPoint& a, const MapPoint& b) {
  return a.x_m == b.x_m && a.y_m == b.y_m && a.z_m == b.z_m && a.reflectivity == b.reflectivity;
}
struct StoredColor { VoxelKey key; MapPoint point; };
struct ResetStatement {
  sqlite3_stmt* statement;
  ~ResetStatement() { sqlite3_reset(statement); sqlite3_clear_bindings(statement); }
};
}

class CameraRgbArchive::Impl {
 public:
  explicit Impl(std::filesystem::path path) : path_(std::move(path)) {
    if (!path_.empty()) {
      // Reserve the new name atomically, including rejection of existing links.
      FILE* file = std::fopen(path_.string().c_str(), "wbx");
      if (!file) throw std::runtime_error("Cannot create new RGB SQLite archive: " + path_.string());
      if (std::fclose(file)) throw std::runtime_error("Cannot close new RGB SQLite archive");
      try { open(); } catch (...) { close(); throw; }
    }
  }
  ~Impl() { close(); }

  void open() {
    require_healthy();
    if (database_) return;
    if (sqlite3_open_v2(path_.string().c_str(), &database_, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE,
                        nullptr) != SQLITE_OK) fail("open");
    execute("PRAGMA journal_mode=WAL; PRAGMA synchronous=FULL; PRAGMA cache_size=-8192; "
            "PRAGMA mmap_size=0; PRAGMA temp_store=FILE; PRAGMA cache_spill=ON; PRAGMA wal_autocheckpoint=1000;");
    execute("CREATE TABLE metadata(key TEXT PRIMARY KEY,value TEXT NOT NULL) WITHOUT ROWID;"
            "INSERT INTO metadata VALUES('schema_version','1'),('coordinate_frame','slam_local_m'),"
            "('color_quality','provisional'),('spatial_calibration_verified','false'),"
            "('clock_alignment_verified','false'),('timestamps','uint64 little-endian blobs'),"
            "('representative_policy','exact xyz and reflectivity; one current representative per voxel');"
            "CREATE TABLE rgb_colors("
            "kx INTEGER NOT NULL,ky INTEGER NOT NULL,kz INTEGER NOT NULL,"
            "bx INTEGER NOT NULL,by INTEGER NOT NULL,bz INTEGER NOT NULL,"
            "x REAL NOT NULL,y REAL NOT NULL,z REAL NOT NULL,reflectivity INTEGER NOT NULL,"
            "red INTEGER NOT NULL,green INTEGER NOT NULL,blue INTEGER NOT NULL,"
            "camera_timestamp_ns BLOB NOT NULL,lidar_point_timestamp_ns BLOB NOT NULL,"
            "PRIMARY KEY(kx,ky,kz)) WITHOUT ROWID;"
            "CREATE INDEX rgb_block ON rgb_colors(bx,by,bz);"
            "CREATE TABLE counts(id INTEGER PRIMARY KEY CHECK(id=1),colors INTEGER NOT NULL);"
            "INSERT INTO counts VALUES(1,0);"
            "CREATE TRIGGER rgb_insert AFTER INSERT ON rgb_colors BEGIN UPDATE counts SET colors=colors+1 WHERE id=1; END;"
            "CREATE TRIGGER rgb_delete AFTER DELETE ON rgb_colors BEGIN UPDATE counts SET colors=colors-1 WHERE id=1; END;");
    upsert_ = prepare("INSERT INTO rgb_colors VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?) "
        "ON CONFLICT(kx,ky,kz) DO UPDATE SET x=excluded.x,y=excluded.y,z=excluded.z,"
        "reflectivity=excluded.reflectivity,red=excluded.red,green=excluded.green,blue=excluded.blue,"
        "camera_timestamp_ns=excluded.camera_timestamp_ns,lidar_point_timestamp_ns=excluded.lidar_point_timestamp_ns "
        "WHERE rgb_colors.x!=excluded.x OR rgb_colors.y!=excluded.y OR rgb_colors.z!=excluded.z "
        "OR rgb_colors.reflectivity!=excluded.reflectivity OR rgb_colors.red!=excluded.red "
        "OR rgb_colors.green!=excluded.green OR rgb_colors.blue!=excluded.blue "
        "OR rgb_colors.camera_timestamp_ns!=excluded.camera_timestamp_ns "
        "OR rgb_colors.lidar_point_timestamp_ns!=excluded.lidar_point_timestamp_ns");
    select_key_ = prepare("SELECT kx,ky,kz,x,y,z,reflectivity,red,green,blue FROM rgb_colors WHERE kx=? AND ky=? AND kz=?");
    select_block_ = prepare("SELECT kx,ky,kz,x,y,z,reflectivity,red,green,blue FROM rgb_colors WHERE bx=? AND by=? AND bz=?");
    delete_key_ = prepare("DELETE FROM rgb_colors WHERE kx=? AND ky=? AND kz=?");
    delete_block_ = prepare("DELETE FROM rgb_colors WHERE bx=? AND by=? AND bz=?");
    count_ = prepare("SELECT colors FROM counts WHERE id=1");
  }
  void close() noexcept {
    for (auto* statement : statements_) sqlite3_finalize(statement);
    statements_.clear();
    if (database_) sqlite3_close_v2(std::exchange(database_, nullptr));
  }
  [[noreturn]] void fail(const char* operation) const {
    if (error_.empty()) error_ = std::string("RGB SQLite archive ") + operation + ": " +
        (database_ ? sqlite3_errmsg(database_) : "database unavailable");
    throw std::runtime_error(error_);
  }
  void require_healthy() const { if (!error_.empty()) throw std::runtime_error(error_); }
  void execute(const char* sql) const {
    if (sqlite3_exec(database_, sql, nullptr, nullptr, nullptr) != SQLITE_OK) fail("statement");
  }
  sqlite3_stmt* prepare(const char* sql) {
    sqlite3_stmt* statement = nullptr;
    if (sqlite3_prepare_v2(database_, sql, -1, &statement, nullptr) != SQLITE_OK) fail("prepare");
    statements_.push_back(statement);
    return statement;
  }
  void bind_int(sqlite3_stmt* statement, int index, int value) const {
    if (sqlite3_bind_int(statement, index, value) != SQLITE_OK) fail("bind integer");
  }
  void bind_real(sqlite3_stmt* statement, int index, double value) const {
    if (sqlite3_bind_double(statement, index, value) != SQLITE_OK) fail("bind coordinate");
  }
  void bind_time(sqlite3_stmt* statement, int index, uint64_t value) const {
    std::array<unsigned char, 8> bytes{};
    for (size_t i = 0; i < bytes.size(); ++i) bytes[i] = static_cast<unsigned char>(value >> (8 * i));
    if (sqlite3_bind_blob(statement, index, bytes.data(), bytes.size(), SQLITE_TRANSIENT) != SQLITE_OK)
      fail("bind timestamp");
  }
  template<class Key> void bind_key(sqlite3_stmt* statement, const Key& key) const {
    bind_int(statement, 1, key.x); bind_int(statement, 2, key.y); bind_int(statement, 3, key.z);
  }
  int step(sqlite3_stmt* statement) const {
    const int result = sqlite3_step(statement);
    if (result != SQLITE_ROW && result != SQLITE_DONE) fail("step/write (capture incomplete)");
    return result;
  }
  StoredColor read(sqlite3_stmt* statement) const {
    StoredColor stored;
    stored.key = {sqlite3_column_int(statement, 0), sqlite3_column_int(statement, 1), sqlite3_column_int(statement, 2)};
    stored.point = {.x_m = sqlite3_column_double(statement, 3), .y_m = sqlite3_column_double(statement, 4),
                    .z_m = sqlite3_column_double(statement, 5), .reflectivity = static_cast<uint8_t>(sqlite3_column_int(statement, 6)),
                    .rgb = {static_cast<uint8_t>(sqlite3_column_int(statement, 7)),
                            static_cast<uint8_t>(sqlite3_column_int(statement, 8)),
                            static_cast<uint8_t>(sqlite3_column_int(statement, 9))}, .has_color = true};
    return stored;
  }
  std::vector<StoredColor> block_colors(const BlockKey& key) const {
    std::vector<StoredColor> result;
    if (!database_ || !block_revisions_.contains(key)) return result;
    ResetStatement reset{select_block_}; bind_key(select_block_, key);
    while (step(select_block_) == SQLITE_ROW) result.push_back(read(select_block_));
    return result; // At most 512 rows: this query never materializes the whole archive.
  }
  std::optional<MapPoint> lookup(const VoxelKey& key) const {
    if (!database_) return {};
    ResetStatement reset{select_key_}; bind_key(select_key_, key);
    if (step(select_key_) == SQLITE_ROW) return read(select_key_).point;
    return {};
  }
  void refresh_count() {
    ResetStatement reset{count_};
    if (step(count_) != SQLITE_ROW) fail("read row count");
    const auto value = sqlite3_column_int64(count_, 0);
    if (value < 0 || uint64_t(value) > std::numeric_limits<size_t>::max()) fail("invalid row count");
    size_ = static_cast<size_t>(value);
  }
  void transaction(const std::function<void()>& body) {
    execute("BEGIN IMMEDIATE");
    try { body(); execute("COMMIT"); refresh_count(); }
    catch (...) {
      // Rollback is best-effort after disk-full/I/O errors. Preserve the first
      // error and make all further export/write operations fail explicitly.
      sqlite3_exec(database_, "ROLLBACK", nullptr, nullptr, nullptr);
      if (error_.empty()) error_ = "RGB SQLite archive transaction aborted; capture incomplete";
      throw;
    }
  }
  void prune(const SparseVoxelMap& canvas) {
    require_healthy();
    if (!database_ || last_revision_ == canvas.revision()) return;
    bool changed = false;
    for (const auto& [key, revision] : block_revisions_) {
      const auto* block = canvas.find_block(key);
      if (!block || block->revision != revision) { changed = true; break; }
    }
    if (changed) transaction([&] {
      for (auto it = block_revisions_.begin(); it != block_revisions_.end();) {
        const auto* block = canvas.find_block(it->first);
        if (block && block->revision == it->second) { ++it; continue; }
        if (!block) {
          ResetStatement reset{delete_block_}; bind_key(delete_block_, it->first); step(delete_block_);
          it = block_revisions_.erase(it); continue;
        }
        const auto records = block_colors(it->first);
        bool remaining = false;
        for (const auto& record : records) {
          const auto* voxel = canvas.find(record.key);
          if (voxel && !voxel->samples.empty() && same_point(voxel->samples.back(), record.point)) remaining = true;
          else { ResetStatement reset{delete_key_}; bind_key(delete_key_, record.key); step(delete_key_); }
        }
        if (remaining) { it->second = block->revision; ++it; }
        else it = block_revisions_.erase(it);
      }
    });
    last_revision_ = canvas.revision();
  }
  void update(const SparseVoxelMap& canvas, std::span<const MapPoint> points,
              std::span<const ProjectedCameraColor> colors) {
    require_healthy();
    if (colors.empty()) { prune(canvas); return; }
    open(); prune(canvas);
    const double limit = canvas.config().voxel_size_m * canvas.config().voxel_size_m;
    transaction([&] {
      for (const auto& color : colors) {
        if (color.point_index >= points.size()) continue;
        const auto& point = points[color.point_index];
        const auto key = canvas.voxel_key_for(point);
        if (!key) continue;
        const auto* voxel = canvas.find(*key);
        if (!voxel || voxel->samples.empty()) continue;
        const auto& representative = voxel->samples.back();
        const double dx = point.x_m - representative.x_m, dy = point.y_m - representative.y_m,
                     dz = point.z_m - representative.z_m;
        if (dx * dx + dy * dy + dz * dz > limit) continue;
        const auto address = SparseVoxelMap::address_for(*key);
        ResetStatement reset{upsert_}; bind_key(upsert_, *key);
        bind_int(upsert_, 4, address.block.x); bind_int(upsert_, 5, address.block.y); bind_int(upsert_, 6, address.block.z);
        bind_real(upsert_, 7, representative.x_m); bind_real(upsert_, 8, representative.y_m); bind_real(upsert_, 9, representative.z_m);
        bind_int(upsert_, 10, representative.reflectivity);
        for (int i = 0; i < 3; ++i) bind_int(upsert_, 11 + i, color.rgb[i]);
        bind_time(upsert_, 14, color.camera_timestamp_ns); bind_time(upsert_, 15, color.point_timestamp_ns);
        step(upsert_);
        block_revisions_[address.block] = canvas.find_block(address.block)->revision;
      }
    });
  }
  void apply(const SparseVoxelMap& canvas, std::span<MapPoint> points) const {
    require_healthy();
    for (auto& point : points) {
      const auto key = canvas.voxel_key_for(point);
      if (!key) continue;
      const auto* voxel = canvas.find(*key);
      if (!voxel || voxel->samples.empty() || !same_point(voxel->samples.back(), point)) continue;
      const auto stored = lookup(*key);
      if (stored && same_point(*stored, point)) {
        point.rgb = stored->rgb; point.has_color = true; point.color_timestamp_ns = 0;
      }
    }
  }
  void for_each(const SparseVoxelMap& canvas, bool include_uncolored,
                const std::function<void(const MapPoint&)>& visitor,
                const DirectionalMapView* coverage) const {
    require_healthy();
    std::vector<BlockKey> keys;
    keys.reserve(canvas.block_count());
    for (const auto& [key, block] : canvas.blocks())
      if (include_uncolored || block_revisions_.contains(key)) keys.push_back(key);
    std::sort(keys.begin(), keys.end(), [](const auto& a, const auto& b) {
      if (a.x != b.x) return a.x < b.x;
      if (a.y != b.y) return a.y < b.y;
      return a.z < b.z;
    });
    for (const auto& key : keys) {
      std::array<std::optional<MapPoint>, kVoxelsPerBlock> colors{};
      for (const auto& record : block_colors(key)) colors[SparseVoxelMap::address_for(record.key).local_index] = record.point;
      const auto* block = canvas.find_block(key);
      for (size_t i = 0; i < block->voxels.size(); ++i) {
        if (block->voxels[i].samples.empty()) continue;
        auto point = block->voxels[i].samples.back();
        point.has_color = false; point.rgb = {140, 140, 140}; point.color_timestamp_ns = 0;
        if (colors[i] && same_point(*colors[i], point)) { point.rgb = colors[i]->rgb; point.has_color = true; }
        if ((include_uncolored || point.has_color) && (!coverage || coverage->contains(canvas, point)))
          visitor(point);
      }
    }
  }
  void clear() {
    require_healthy();
    if (database_) transaction([&] { execute("DELETE FROM rgb_colors"); });
    block_revisions_.clear(); last_revision_ = UINT64_MAX; size_ = 0;
  }
  void checkpoint() {
    require_healthy();
    if (database_ && sqlite3_wal_checkpoint_v2(database_, nullptr, SQLITE_CHECKPOINT_FULL, nullptr, nullptr) != SQLITE_OK)
      fail("checkpoint");
  }
  std::filesystem::path path_;
  sqlite3* database_ = nullptr;
  std::vector<sqlite3_stmt*> statements_;
  sqlite3_stmt *upsert_ = nullptr, *select_key_ = nullptr, *select_block_ = nullptr,
               *delete_key_ = nullptr, *delete_block_ = nullptr, *count_ = nullptr;
  std::unordered_map<BlockKey, uint64_t, BlockKeyHash> block_revisions_;
  uint64_t last_revision_ = UINT64_MAX;
  size_t size_ = 0;
  mutable std::string error_;
};

CameraRgbArchive::CameraRgbArchive(std::filesystem::path path) : impl_(std::make_unique<Impl>(std::move(path))) {}
CameraRgbArchive::~CameraRgbArchive() = default;
void CameraRgbArchive::clear() { impl_->clear(); }
void CameraRgbArchive::prune(const SparseVoxelMap& canvas) { impl_->prune(canvas); }
void CameraRgbArchive::update(const SparseVoxelMap& canvas, std::span<const MapPoint> points,
                            std::span<const ProjectedCameraColor> colors) { impl_->update(canvas, points, colors); }
void CameraRgbArchive::apply(const SparseVoxelMap& canvas, std::span<MapPoint> points) const { impl_->apply(canvas, points); }
size_t CameraRgbArchive::size() const { return impl_->size_; }
size_t CameraRgbArchive::count(const SparseVoxelMap& canvas, bool include_uncolored) {
  prune(canvas); return include_uncolored ? canvas.voxel_count() : size();
}
void CameraRgbArchive::for_each(const SparseVoxelMap& canvas, bool include_uncolored,
                                const std::function<void(const MapPoint&)>& visitor,
                                const DirectionalMapView* coverage) const {
  impl_->for_each(canvas, include_uncolored, visitor, coverage);
}
void CameraRgbArchive::checkpoint() { impl_->checkpoint(); }
bool CameraRgbArchive::healthy() const noexcept { return impl_->error_.empty(); }
std::string CameraRgbArchive::last_error() const { return impl_->error_; }
size_t CameraRgbArchive::page_cache_bytes() const noexcept {
  int current = 0, peak = 0;
  if (!impl_->database_ || sqlite3_db_status(impl_->database_, SQLITE_DBSTATUS_CACHE_USED, &current, &peak, 0) != SQLITE_OK)
    return 0;
  return static_cast<size_t>(std::max(0, current));
}
}  // namespace atlas::slam

#pragma once

#include <atlas/sensors/ISensorDataSink.hpp>
#include <atlas/ui/ui_stream_server_config.hpp>
#include <atlas/ui/WireProtocol.hpp>
#include <atlas/ui/GnssWireProtocol.hpp>
#include <cstdint>
#include <functional>
#include <atlas/sensors/CameraRgbFrame.hpp>
#include <memory>
#include <string>

namespace atlas::ui {

struct UiStreamServerStats {
  uint64_t frames_sent = 0;
  uint64_t points_sent = 0;
  uint64_t dropped_points = 0;
  uint64_t warnings_sent = 0;
  uint64_t slam_statuses_sent = 0;
  uint64_t geometry_snapshots_sent = 0;
  uint64_t control_point_snapshots_sent = 0;
  uint64_t geometry_errors = 0;
  uint64_t camera_frames_received = 0;
  uint64_t camera_frames_rejected = 0;
  bool client_connected = false;
};

class UiStreamServer final : public atlas::sensors::ISensorDataSink {
 public:
  using CameraHandler = std::function<bool(sensors::CameraRgbFrame)>;
  explicit UiStreamServer(UiStreamServerConfig config = {}, CameraHandler camera_handler = {});
  ~UiStreamServer() override;

  UiStreamServer(const UiStreamServer&) = delete;
  UiStreamServer& operator=(const UiStreamServer&) = delete;

  [[nodiscard]] bool start();
  void stop() noexcept;
  [[nodiscard]] bool running() const noexcept;
  [[nodiscard]] std::string last_error() const;
  [[nodiscard]] UiStreamServerStats stats() const noexcept;

  void on_lidar_frame(const atlas::sensors::LidarFrame& frame) override;
  /// World-map display snapshot. The provisional flag belongs to this snapshot
  /// only and is cleared by the next ordinary snapshot, including an empty one.
  void publish_map_snapshot(const atlas::sensors::LidarFrame& frame, bool provisional_rgb = false,
                            wire::ReferenceWallSelection wall = {});
  void on_sensor_warning(const atlas::sensors::SensorWarning& warning) override;
  // At shutdown a producer may wait for this particular frame to reach the
  // socket before stopping the server. A disconnected client never blocks it.
  void publish_slam_status(const wire::SlamStatus& status, bool wait_for_send = false);
  void publish_slam_pose(const wire::SlamPoseStatus& pose);
  void publish_structural_reference(const slam::StructuralReferenceStatus& status);
  void publish_camera_sync_status(const wire::CameraSyncStatus& status);
  void publish_loop_closure(const wire::LiveLoopStatus& status);
  void publish_control_points(const wire::ControlPointSnapshot& snapshot);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace atlas::ui

#include "StorageTestSupport.hpp"
#include <atlas/ui/UiStreamServer.hpp>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>
#include <limits>
#include <thread>

namespace {
struct Socket {
  int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  Socket() { REQUIRE(fd >= 0); }
  ~Socket() { ::close(fd); }
};
uint16_t available_port() {
  Socket socket;
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  REQUIRE(::bind(socket.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
  socklen_t size = sizeof(address);
  REQUIRE(::getsockname(socket.fd, reinterpret_cast<sockaddr*>(&address), &size) == 0);
  return ntohs(address.sin_port);
}
uint32_t integer(const std::vector<std::byte>& bytes, size_t offset) {
  uint32_t value = 0;
  for (size_t i = 0; i < 4; ++i) value |= uint32_t(std::to_integer<uint8_t>(bytes.at(offset + i))) << (8 * i);
  return value;
}
void receive_exact(int fd, std::span<std::byte> bytes) {
  size_t offset = 0;
  while (offset < bytes.size()) {
    const auto count = ::recv(fd, bytes.data() + offset, bytes.size() - offset, 0);
    REQUIRE(count > 0);
    offset += static_cast<size_t>(count);
  }
}
std::vector<std::byte> receive_message(int fd) {
  std::vector<std::byte> bytes(atlas::ui::wire::kHeaderSize);
  receive_exact(fd, bytes);
  REQUIRE(integer(bytes, 0) == atlas::ui::wire::kMagic);
  const auto size = integer(bytes, 8);
  REQUIRE(size <= 1024);
  bytes.resize(bytes.size() + size);
  receive_exact(fd, std::span(bytes).subspan(atlas::ui::wire::kHeaderSize));
  return bytes;
}
void connect_viewer(Socket& socket, uint16_t port) {
  const timeval timeout{2, 0};
  REQUIRE(::setsockopt(socket.fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = htons(port);
  REQUIRE(::connect(socket.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
  const auto hello = receive_message(socket.fd);
  REQUIRE(std::to_integer<uint8_t>(hello[6]) == 1);
}
void terminal_status_survives_shutdown(bool world_frame) {
  atlas::ui::UiStreamServerConfig config;
  config.port = available_port();
  config.service_name.clear();
  config.world_frame = world_frame;
  config.live_geometry = false;
  atlas::ui::UiStreamServer server(config);
  REQUIRE(server.start());
  Socket viewer;
  connect_viewer(viewer, config.port);
  for (unsigned i = 0; i < 200 && !server.stats().client_connected; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  REQUIRE(server.stats().client_connected);
  const std::string reason = "[ATLAS CAPTURE] RAW failed: Capture close failed";
  atlas::ui::wire::SlamStatus terminal{.state=atlas::ui::wire::SlamTrackingState::Lost,
                                       .fatal_error=true, .message=reason};
  server.publish_slam_status(terminal, true);
  server.stop();
  const auto frame = receive_message(viewer.fd);
  REQUIRE(integer(frame, 28) == atlas::ui::wire::kSensorStatusSlam);
  REQUIRE(frame[34] == std::byte{3} && frame[35] == std::byte{1});
  const auto offset = atlas::ui::wire::kHeaderSize + atlas::ui::wire::kSlamStatusFixedSize;
  REQUIRE(std::string(reinterpret_cast<const char*>(frame.data()+offset), frame.size()-offset) == reason);
}
void snapshot_flags() {
  atlas::ui::UiStreamServerConfig config;
  config.port = available_port();
  config.service_name.clear();
  config.world_frame = true;
  config.live_geometry = false;
  config.frame_interval = std::chrono::milliseconds(10);
  atlas::ui::UiStreamServer server(config);
  REQUIRE(server.start());
  Socket viewer;
  connect_viewer(viewer, config.port);
  for (unsigned i = 0; i < 200 && !server.stats().client_connected; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  REQUIRE(server.stats().client_connected);
  atlas::sensors::LidarFrame snapshot;
  snapshot.timestamp.nanoseconds = 1234;
  snapshot.points.push_back({.x_m = 1, .reflectivity = 90, .rgb = {20, 40, 200}, .has_color = true});
  server.publish_map_snapshot(snapshot, true);
  const auto preview = receive_message(viewer.fd);
  REQUIRE(integer(preview, 28) == 7 && integer(preview, 24) == 1);
  REQUIRE(preview[44] == std::byte{20} && preview[47] == std::byte{1});
  // Expiration must replace BOTH the flag and display RGB at the same pose
  // timestamp; no newly accepted scan is needed to clear the client view.
  snapshot.points[0].has_color = false;
  server.publish_map_snapshot(snapshot, false);
  const auto ordinary = receive_message(viewer.fd);
  REQUIRE(integer(ordinary, 28) == 1 && integer(ordinary, 16) == 1234);
  REQUIRE(ordinary[44] == std::byte{90} && ordinary[47] == std::byte{0});
  // Active display permission is distinct from having any colored samples.
  server.publish_map_snapshot(snapshot, true);
  const auto waiting = receive_message(viewer.fd);
  REQUIRE(integer(waiting, 28) == 7 && waiting[47] == std::byte{0});
  snapshot.points.clear();
  server.publish_map_snapshot(snapshot, true);
  const auto empty = receive_message(viewer.fd);
  REQUIRE(integer(empty, 28) == 1 && integer(empty, 24) == 0);
  // A replacement connection starts ordinary; it inherits no pending flag.
  Socket replacement;
  connect_viewer(replacement, config.port);
  snapshot.points.push_back({.x_m = 1, .reflectivity = 70});
  server.on_lidar_frame(snapshot);
  const auto reconnected = receive_message(replacement.fd);
  REQUIRE(integer(reconnected, 28) == 1 && reconnected[47] == std::byte{0});
  // A valid black color is RGB, even though all three channels are zero.
  snapshot.points[0].has_color = true;
  snapshot.points[0].rgb = {0, 0, 0};
  server.publish_map_snapshot(snapshot);
  const auto black = receive_message(replacement.fd);
  REQUIRE(integer(black, 28) == 3 && black[44] == std::byte{0} && black[47] == std::byte{1});
  server.publish_loop_closure({.timestamp_ns=1234, .revision=1, .loop_count=1, .enabled=true});
  snapshot.points[0].x_m = 2;
  server.publish_map_snapshot(snapshot);
  const auto revision = receive_message(replacement.fd);
  REQUIRE(std::to_integer<uint8_t>(revision[6]) == 2);
  REQUIRE(integer(revision, 28) == atlas::ui::wire::kSensorStatusLiveLoop && integer(revision, 36) == 1);
  const auto corrected = receive_message(replacement.fd);
  REQUIRE(std::to_integer<uint8_t>(corrected[6]) == 10 && integer(corrected, 32) == 0x40000000U);
  Socket reconnect_after_correction;
  connect_viewer(reconnect_after_correction, config.port);
  const auto replayed_revision = receive_message(reconnect_after_correction.fd);
  REQUIRE(integer(replayed_revision, 28) == atlas::ui::wire::kSensorStatusLiveLoop);
  REQUIRE(integer(replayed_revision, 36) == 1);
  server.publish_map_snapshot(snapshot);
  const auto latest = receive_message(reconnect_after_correction.fd);
  REQUIRE(std::to_integer<uint8_t>(latest[6]) == 10 && integer(latest, 32) == 0x40000000U);
  server.stop();
}

void wall_mask_tracks_sent_rgb_points() {
  atlas::ui::UiStreamServerConfig config;
  config.port = available_port();
  config.service_name.clear();
  config.world_frame = true;
  config.live_geometry = false;
  config.max_pending_points = 8;
  config.max_points_per_frame = 3;
  config.frame_interval = std::chrono::milliseconds(10);
  atlas::ui::UiStreamServer server(config);
  REQUIRE(server.start());
  Socket viewer;
  connect_viewer(viewer, config.port);
  for (unsigned i = 0; i < 200 && !server.stats().client_connected; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  REQUIRE(server.stats().client_connected);
  atlas::sensors::LidarFrame snapshot;
  snapshot.timestamp.nanoseconds = 4400;
  for (uint8_t i = 0; i < 10; ++i)
    snapshot.points.push_back({.x_m = float(i), .rgb = {i,i,i}, .has_color = i != 4});
  snapshot.points[1].x_m = std::numeric_limits<float>::quiet_NaN();
  // Queue cap, finite checks and decimation retain original indices 0,4,7.
  // Source 4 belongs to the support but has no RGB. Source 0 is valid black.
  atlas::ui::wire::ReferenceWallSelection wall{.reference_id = 6,
      .reference_timestamp_ns = 4300, .point_indices = {0,1,2,4,7,8}};
  server.publish_map_snapshot(snapshot, true, wall);
  const auto mask = receive_message(viewer.fd);
  const auto cloud = receive_message(viewer.fd);
  REQUIRE(integer(mask, 28) == atlas::ui::wire::kSensorStatusReferenceWallMask);
  REQUIRE(integer(mask, 16) == 4400 && integer(mask, 24) == 3 && integer(mask, 8) == 25);
  REQUIRE(integer(mask, 32) == 1 && integer(mask, 36) == integer(cloud, 12));
  REQUIRE(integer(mask, 40) == 6 && integer(mask, 44) == 0 && integer(mask, 48) == 4300);
  REQUIRE(mask[56] == std::byte{0b101});
  REQUIRE(integer(cloud, 28) == 7 && integer(cloud, 24) == 3);
  REQUIRE(cloud[44] == std::byte{0} && cloud[47] == std::byte{1});
  REQUIRE(cloud[63] == std::byte{0} && cloud[76] == std::byte{7} && cloud[79] == std::byte{1});
  // A receiver unaware of subtype 9 sees exactly the same RGB cloud data.
  // The next frame has no mask even with the same capture timestamp.
  server.publish_map_snapshot(snapshot, true);
  const auto unmarked = receive_message(viewer.fd);
  REQUIRE(integer(unmarked, 28) == 7 && unmarked.size() == cloud.size());
  REQUIRE(std::equal(cloud.begin()+32, cloud.end(), unmarked.begin()+32));
  server.stop();
}
}
int main() {
  try { snapshot_flags(); wall_mask_tracks_sent_rgb_points();
    terminal_status_survives_shutdown(true); terminal_status_survives_shutdown(false); }
  catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
  std::cout << "RGB preview snapshot flags, same-pose clearing, empty maps and reconnect passed\n";
}

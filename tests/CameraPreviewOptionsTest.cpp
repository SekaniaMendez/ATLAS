#include "StorageTestSupport.hpp"
#include "../apps/common/CameraPreviewOptions.hpp"
#include "../apps/common/SlamAppSupport.hpp"
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

namespace {
atlas::apps::CameraPreviewOptions parse(std::vector<std::string> arguments) {
  atlas::apps::CameraPreviewOptions options;
  std::vector<char*> argv;
  for (auto& value : arguments) argv.push_back(value.data());
  for (int i = 0; i < static_cast<int>(argv.size()); ++i)
    REQUIRE(options.parse(argv[i], i, static_cast<int>(argv.size()), argv.data()));
  return options;
}
const std::vector<std::string> complete{
    "--rgb-preview-offset-ns", "-9223372036854775808",
    "--rgb-preview-uncertainty-ns", "50000000",
    "--rgb-preview-lidar-clock", "unsynchronized",
    "--rgb-preview-valid-for-s", "900",
    "--rgb-preview-rotation", "1,0,0,0,1,0,0,0,1",
    "--rgb-preview-translation", ".05,-.06,.1"};
void options_test() {
  REQUIRE(!atlas::apps::CameraPreviewOptions{}.config(false).enabled);
  const auto options = parse(complete);
  const auto config = options.config(true);
  REQUIRE(config.enabled && config.phone_to_lidar_offset_ns == std::numeric_limits<int64_t>::min());
  REQUIRE(config.clock_uncertainty_ns == 50'000'000 && config.valid_for_ns == 900'000'000'000ULL);
  REQUIRE(config.lidar_clock == atlas::timesync::ClockSource::Unsynchronized);
  REQUIRE(!config.persist_colors_for_export);
  REQUIRE(config.expected_rotation[8] == 1 && config.expected_translation[1] == -.06);
  REQUIRE(!atlas::apps::CameraFusionOptions{}.config(true).clock_alignment_verified);
  rejects([&] { options.config(false); });
  rejects([&] { options.config(true, true); });
  // Missing ANY of the six fields must fail, even when the others are valid.
  for (size_t i = 0; i < complete.size(); i += 2) {
    auto missing = complete;
    missing.erase(missing.begin() + static_cast<ptrdiff_t>(i), missing.begin() + static_cast<ptrdiff_t>(i + 2));
    rejects([&] { parse(missing).config(true); });
  }
  auto check_invalid = [&](size_t value_index, const std::string& value) {
    auto args = complete; args[value_index] = value;
    rejects([&] { parse(args).config(true); });
  };
  check_invalid(1, "9223372036854775808");
  check_invalid(1, "12x");
  check_invalid(3, "-1");
  check_invalid(3, "50000001");
  check_invalid(5, "unknown");
  check_invalid(7, "0");
  check_invalid(7, "901");
  check_invalid(7, "18446744073709551615");
  check_invalid(7, "1.5");
  check_invalid(9, "1,0,0,0,1,0,0,0,-1"); // reflection, not rotation
  check_invalid(9, "1,0,0,0,1,0,0,0,2");
  check_invalid(9, "1,0,0,0,1,0,0,0,nan");
  check_invalid(9, "1,0,0,0,1,0,0,0");
  check_invalid(9, "1,0,0,0,1,0,0,0,1,0");
  check_invalid(11, "0,inf,0");
  check_invalid(11, "0,0");
  check_invalid(11, "0,0,0x");
  rejects([] { parse({"--rgb-preview-offset-ns"}); });
  for (const auto& clock : {"ptp", "gps"}) {
    auto args = complete; args[5] = clock;
    REQUIRE(parse(args).config(true).enabled);
  }
  const std::vector<std::string> continuous{
    "--rgb-preview-continuous-sync", "--rgb-preview-lidar-clock", "unsynchronized",
    "--rgb-preview-rotation", "1,0,0,0,1,0,0,0,1", "--rgb-preview-translation", "0,0,0"};
  const auto dynamic = parse(continuous).config(true);
  REQUIRE(dynamic.continuous_time_sync && dynamic.valid_for_ns == 0);
  REQUIRE(dynamic.clock_uncertainty_ns == UINT64_MAX);
  for (const auto option : {"--rgb-preview-offset-ns", "--rgb-preview-uncertainty-ns", "--rgb-preview-valid-for-s"}) {
    auto mixed = continuous; mixed.insert(mixed.end(), {option, "1"});
    rejects([&] { parse(mixed).config(true); });
  }
  auto display = continuous;
  display.insert(display.end(), {"--rgb-preview-display-voxels", "5000000"});
  REQUIRE(parse(display).config(true).maximum_display_voxels == 5'000'000);
  display.back() = "5000001";
  rejects([&] { parse(display).config(true); });
  atlas::apps::CameraFusionOptions strict;
  strict.offset = 0;
  REQUIRE(strict.specified());
  rejects([&] { options.config(true, strict.specified()); });
}
void output_paths_test() {
  TempDirectory directory;
  atlas::apps::SlamOutputPaths paths;
  paths.preview_ply = directory.path / "rgb.ply";
  rejects([&] { paths.validate(false, true); });
  rejects([&] { paths.validate(true); });
  paths.validate(true, true);
  REQUIRE(!std::filesystem::exists(paths.preview_ply)); // Preflight does not create the output.
  for (const auto member : {&atlas::apps::SlamOutputPaths::map, &atlas::apps::SlamOutputPaths::ply,
                            &atlas::apps::SlamOutputPaths::trajectory, &atlas::apps::SlamOutputPaths::session_report}) {
    auto duplicate = paths;
    duplicate.*member = paths.preview_ply;
    rejects([&] { duplicate.validate(true, true); });
    duplicate.*member = directory.path / "." / "rgb.ply";
    rejects([&] { duplicate.validate(true, true); });
  }
  auto normal = paths;
  normal.preview_ply.clear();
  normal.ply = directory.path / "normal.ply";
  normal.validate(true); // Ordinary exports do not require experimental RGB.
  {
    std::ofstream file(paths.preview_ply);
    file << "existing capture";
  }
  rejects([&] { paths.validate(true, true); });
  std::filesystem::remove(paths.preview_ply);
  std::filesystem::create_symlink(directory.path / "missing-target.ply", paths.preview_ply);
  rejects([&] { paths.validate(true, true); });

  // The app must still invoke archive export when no stable map was created;
  // an empty valid PLY is different from silently omitting the requested file.
  atlas::slam::VoxelSlamConfig slam_config;
  slam_config.camera_preview = parse(complete).config(true);
  slam_config.camera_preview.persist_colors_for_export = true;
  atlas::slam::VoxelSlamEngine engine(slam_config);
  engine.finish();
  atlas::apps::SlamOutputPaths empty_capture;
  empty_capture.preview_ply = directory.path / "empty-capture.ply";
  empty_capture.validate(true, true);
  empty_capture.save(engine);
  std::ifstream archive(empty_capture.preview_ply);
  std::ostringstream content;
  content << archive.rdbuf();
  REQUIRE(content.str().find("element vertex 0\n") != std::string::npos);
  REQUIRE(content.str().find("spatial_calibration_verified=false") != std::string::npos);
}
}
int main() {
  try { options_test(); output_paths_test(); }
  catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
  std::cout << "RGB preview CLI completeness, bounds, transform, fusion isolation and archive output preflight passed\n";
}

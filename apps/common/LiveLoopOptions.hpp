#pragma once
#include <stdexcept>
#include <string_view>

namespace atlas::apps {
/// Direct executables opt in; session launchers explicitly choose their default.
struct LiveLoopOptions {
  bool enabled = false;
  bool parse(std::string_view option) {
    if (option == "--live-loop-closure") { enabled = true; return true; }
    if (option == "--no-live-loop-closure") { enabled = false; return true; }
    return false;
  }
  void validate(bool slam_enabled) const {
    if (enabled && !slam_enabled)
      throw std::runtime_error("--live-loop-closure requires --slam");
  }
};
} // namespace atlas::apps

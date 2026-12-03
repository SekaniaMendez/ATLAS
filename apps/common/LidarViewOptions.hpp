#pragma once
#include <atlas/sensors/LidarViewMask.hpp>
#include <stdexcept>
#include <string>

namespace atlas::apps {
struct LidarViewOptions {
  sensors::LidarViewMaskConfig mask;
  double minimum_range_m = .85;
  bool map_only = false;
  explicit LidarViewOptions(bool cable_front_default = false) {
    mask.enabled = cable_front_default;map_only=cable_front_default;
  }
  sensors::LidarViewMaskConfig tracking_mask() const {auto result=mask;if(map_only)result.enabled=false;return result;}
  sensors::LidarViewMaskConfig output_mask() const {auto result=mask;if(!map_only)result.enabled=false;return result;}
  bool parse(const std::string& argument, int& index, int argc, char** argv) {
    if (argument != "--lidar-view" && argument != "--lidar-min-range" && argument != "--lidar-view-scope") return false;
    if (++index >= argc) throw std::runtime_error(argument + " requires a value");
    const std::string value = argv[index];
    if (argument == "--lidar-view-scope") {
      if(value!="map" && value!="all")throw std::runtime_error("--lidar-view-scope must be map or all");
      map_only=value=="map";
    } else if (argument == "--lidar-view") {
      if (value == "all") mask.enabled = false;
      else if (value == "cable-front" || value == "logo-front") {
        mask.enabled = true; mask.forward_yaw_degrees = value == "cable-front" ? 180. : 0.;
      } else throw std::runtime_error("--lidar-view must be cable-front, logo-front or all");
    } else {
      size_t used = 0; minimum_range_m = std::stod(value, &used);
      if (used != value.size() || !std::isfinite(minimum_range_m) || minimum_range_m < .1 || minimum_range_m > 5.)
        throw std::runtime_error("--lidar-min-range must be 0.1..5 metres");
    }
    mask.validate(); return true;
  }
};
}

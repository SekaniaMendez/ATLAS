#pragma once
#include "StructuralRevisitMatcher.hpp"
#include <atlas/sensors/LidarFrame.hpp>

namespace atlas::slam {
/// All three input point sets have been independently voxel-sampled in the
/// current sensor frame. The two observations occupy disjoint spatial cells.
std::optional<StructuralRevisitMatch> align_measured_planes(const StructuralReferenceRecord& reference,
                                                            const PoseEstimate& observed_pose,
                                                            std::span<const sensors::LidarPoint> saved,
                                                            std::span<const sensors::LidarPoint> observation,
                                                            std::span<const sensors::LidarPoint> validation,
                                                            std::string& reason, bool& ambiguous);
}  // namespace atlas::slam

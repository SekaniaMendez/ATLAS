#include "RecoveryReferenceHistory.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <tuple>
#include <unordered_map>

namespace atlas::slam {
namespace {
bool valid_pose(const PoseEstimate& pose) {
  const double q2=pose.qx*pose.qx+pose.qy*pose.qy+pose.qz*pose.qz+pose.qw*pose.qw;
  return pose.state==TrackingState::Tracking &&
      std::isfinite(pose.x_m) && std::isfinite(pose.y_m) && std::isfinite(pose.z_m) &&
      std::isfinite(q2) && q2>1e-12;
}
double squared_distance(const MapPoint& point,const PoseEstimate& pose) {
  const double x=point.x_m-pose.x_m,y=point.y_m-pose.y_m,z=point.z_m-pose.z_m;
  return x*x+y*y+z*z;
}
double squared_distance(const PoseEstimate& a,const PoseEstimate& b) {
  return squared_distance(MapPoint{.x_m=a.x_m,.y_m=a.y_m,.z_m=a.z_m},b);
}
struct RankedCell {
  size_t rank;
  VoxelKey key;
  bool operator<(const RankedCell& other) const {
    return std::tie(rank,key.x,key.y,key.z)<
        std::tie(other.rank,other.key.x,other.key.y,other.key.z);
  }
};
struct Representative {
  MapPoint point;
  double squared_distance_to_center;
};
}

bool RecoveryReferenceHistory::record(const SparseVoxelMap& stable,const PoseEstimate& pose,
    const VoxelSlamConfig& config) {
  if(!valid_pose(pose) || !std::isfinite(config.maximum_range_m) || config.maximum_range_m<=0 ||
      !config.max_matching_blocks)return false;
  if(!snapshots_.empty()) {
    const auto& previous=snapshots_.back().pose;
    if(previous.timestamp.source!=pose.timestamp.source ||
        pose.timestamp.nanoseconds<=previous.timestamp.nanoseconds)return false;
    const auto elapsed=pose.timestamp.nanoseconds-previous.timestamp.nanoseconds;
    if(elapsed<5'000'000'000ULL ||
        (elapsed<10'000'000'000ULL && squared_distance(pose,previous)<1.0))return false;
  }
  const double radius=std::min(kRadiusM,config.maximum_range_m);
  auto grid_config=config.matching_map;
  grid_config.max_samples_per_voxel=1;
  const SparseVoxelMap grid(grid_config);
  std::unordered_map<VoxelKey,Representative,VoxelKeyHash> cells;
  cells.reserve(std::min(kMaximumVoxels,stable.voxel_count()));
  std::priority_queue<RankedCell> selected;
  for(const auto& [block_key,block]:stable.blocks()) {
    (void)block_key;
    for(const auto& cell:block.voxels)for(const auto& point:cell.samples) {
      const auto distance=squared_distance(point,pose);
      if(!std::isfinite(distance) || distance>radius*radius ||
          (grid_config.bounds && !grid_config.bounds->contains(point)))continue;
      const auto key=grid.voxel_key_for(point);
      if(!key)continue;
      const auto center=grid.voxel_center(*key);
      const double x=point.x_m-center.x_m,y=point.y_m-center.y_m,z=point.z_m-center.z_m;
      const double centered=x*x+y*y+z*z;
      auto found=cells.find(*key);
      if(found!=cells.end()) {
        if(centered<found->second.squared_distance_to_center ||
            (centered==found->second.squared_distance_to_center &&
             std::tie(point.x_m,point.y_m,point.z_m)<
             std::tie(found->second.point.x_m,found->second.point.y_m,found->second.point.z_m)))
          found->second={point,centered};
        continue;
      }
      const RankedCell candidate{VoxelKeyHash{}(*key),*key};
      if(cells.size()==kMaximumVoxels) {
        if(!(candidate<selected.top()))continue;
        cells.erase(selected.top().key);selected.pop();
      }
      // Stable hash priorities sample observed cells independently of input
      // density/hash iteration order. Each retained representative is a real
      // measurement nearest its cell centre, never an averaged ghost surface.
      cells.emplace(*key,Representative{point,centered});selected.push(candidate);
    }
  }
  if(cells.size()<config.minimum_scan_points)return false;
  Snapshot snapshot{pose,{}};
  snapshot.points.reserve(cells.size());
  for(const auto& [key,representative]:cells) {
    (void)key;
    auto point=representative.point;
    point.rgb={0,0,0};point.has_color=false;point.color_timestamp_ns=0;
    snapshot.points.push_back(point);
  }
  std::sort(snapshot.points.begin(),snapshot.points.end(),[](const auto& a,const auto& b){
    return std::tie(a.x_m,a.y_m,a.z_m)<std::tie(b.x_m,b.y_m,b.z_m);
  });
  if(snapshots_.size()==kMaximumSnapshots)snapshots_.erase(snapshots_.begin());
  snapshots_.push_back(std::move(snapshot));
  return true;
}

std::vector<std::unique_ptr<RecoveryMatcher>> RecoveryReferenceHistory::make_matchers(
    const PoseEstimate& anchor,const VoxelSlamConfig& config) const {
  std::vector<std::unique_ptr<RecoveryMatcher>> result;
  if(!valid_pose(anchor) || !std::isfinite(config.maximum_range_m) || config.maximum_range_m<=0 ||
      !config.max_matching_blocks)return result;
  const double radius=std::min(kRadiusM,config.maximum_range_m);
  const auto maximum_blocks=std::min(kMaximumReferenceBlocks,config.max_matching_blocks);
  for(auto it=snapshots_.rbegin();it!=snapshots_.rend();++it) {
    if(it->pose.timestamp.source!=anchor.timestamp.source ||
        it->pose.timestamp.nanoseconds>anchor.timestamp.nanoseconds ||
        squared_distance(it->pose,anchor)>radius*radius)continue;
    auto grid_config=config.matching_map;grid_config.max_samples_per_voxel=1;
    SparseVoxelMap reference(grid_config);
    bool exceeded=false;
    for(const auto& point:it->points) {
      if(squared_distance(point,anchor)>radius*radius)continue;
      const auto key=reference.voxel_key_for(point);
      if(!key)continue;
      if(!reference.find_block(SparseVoxelMap::address_for(*key).block) &&
          reference.block_count()>=maximum_blocks) {exceeded=true;break;}
      reference.insert(point);
    }
    // Do not turn an arbitrary budget-truncated prefix into recovery evidence.
    if(exceeded || reference.voxel_count()<config.minimum_scan_points)continue;
    // Searching every history frame from the latest weak tracking pose traps
    // all searches in the same one-metre ball. Keep the recorded position and
    // attitude of this independently accepted reference as its search origin.
    // Timestamp/segment still belong to the current loss, so retained recovery
    // hypotheses cannot cross clock epochs or reuse old confirmations.
    auto search_anchor=it->pose;
    search_anchor.timestamp=anchor.timestamp;
    search_anchor.segment_id=anchor.segment_id;
    auto matcher=std::make_unique<RecoveryMatcher>(reference,search_anchor,config);
    if(matcher->ready())result.push_back(std::move(matcher));
  }
  return result;
}

}  // namespace atlas::slam

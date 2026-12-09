#include "RecoveryMatcher.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <vector>

namespace atlas::slam {
namespace {
Eigen::Vector3d position(const PoseEstimate& p) {return {p.x_m,p.y_m,p.z_m};}
Eigen::Quaterniond orientation(const PoseEstimate& p) {return {p.qw,p.qx,p.qy,p.qz};}
VoxelRegistrationConfig search_config(VoxelRegistrationConfig c) {
  c.max_query_points=std::max(c.minimum_correspondences,std::min<size_t>(c.max_query_points,1200));return c;
}
VoxelRegistrationConfig patch_config(VoxelRegistrationConfig c) {
  // Reject loose plane associations at mapped edges. Each independent set
  // must still satisfy the final recovery RMS and the local pose bounds.
  c.max_plane_residual_m = std::min(c.max_plane_residual_m, .08);
  c.huber_delta_m = std::min(c.huber_delta_m, .025);
  c.max_rmse_m = std::min(.04,c.max_rmse_m);
  return c;
}
using PatchSets = std::array<std::vector<sensors::LidarPoint>, 2>;
PatchSets partition_view(std::span<const sensors::LidarPoint> points) {
  PatchSets sets;
  for (const auto& p : points) {
    const Eigen::Vector3d cell = (Eigen::Vector3d(p.x_m,p.y_m,p.z_m)/.25).array().floor();
    if (!cell.allFinite() || (cell.array().abs()>INT32_MAX).any()) continue;
    const VoxelKey key{int32_t(cell.x()),int32_t(cell.y()),int32_t(cell.z())};
    sets[VoxelKeyHash{}(key)%2].push_back(p);
  }
  return sets;
}
bool distinct(const PoseEstimate& a,const PoseEstimate& b) {
  return (position(a)-position(b)).norm()>=.12 || orientation(a).angularDistance(orientation(b))>=.06;
}
const char* registration_failure(RegistrationFailure failure) {
  switch(failure) {
    case RegistrationFailure::None:return "registration_not_accepted";
    case RegistrationFailure::InvalidInput:return "invalid_input";
    case RegistrationFailure::EmptyMap:return "empty_map";
    case RegistrationFailure::InsufficientPoints:return "insufficient_points";
    case RegistrationFailure::InsufficientCorrespondences:return "insufficient_correspondences";
    case RegistrationFailure::DegenerateGeometry:return "degenerate_geometry";
    case RegistrationFailure::NumericalFailure:return "numerical_failure";
    case RegistrationFailure::ExcessiveCorrection:return "excessive_correction";
    case RegistrationFailure::DidNotConverge:return "did_not_converge";
    case RegistrationFailure::ExcessiveResidual:return "excessive_residual";
  }
  return "unknown_registration_failure";
}
double overlap(const RegistrationResult& result) {
  return result.query_count ? double(result.correspondences)/double(result.query_count) : 0.0;
}
bool measured_residual(const RegistrationResult& result) {
  return result.query_count && result.correspondences &&
      std::isfinite(result.rmse_m) && result.rmse_m>=0;
}
bool better_diagnostic(const RegistrationResult& a,const RegistrationResult& b) {
  if(a.accepted!=b.accepted)return a.accepted;
  if(measured_residual(a)!=measured_residual(b))return measured_residual(a);
  if(overlap(a)!=overlap(b))return overlap(a)>overlap(b);
  // A default zero residual with no correspondences is not a perfect fit.
  const auto residual=[](const auto& r) {
    return measured_residual(r)?r.rmse_m:std::numeric_limits<double>::infinity();
  };
  if(residual(a)!=residual(b))return residual(a)<residual(b);
  return a.correspondences>b.correspondences;
}
std::string diagnostic(const char* prefix,const char* gate,const RegistrationResult& result,
                       const PoseEstimate& anchor,const PoseEstimate& center,bool imu_hint) {
  std::ostringstream text;
  text.imbue(std::locale::classic());
  text<<std::setprecision(5)<<prefix<<": gate="<<gate<<" rmse=";
  if(measured_residual(result))text<<result.rmse_m;else text<<"unavailable";
  text<<" overlap="<<overlap(result)<<" correspondences="<<result.correspondences
      <<" queries="<<result.query_count<<" condition=";
  if(result.correspondences && result.condition_number>0)text<<result.condition_number;
  else text<<"unavailable";
  text<<" center="<<(imu_hint?"imu":"anchor");
  // Rejected registration returns its input seed, not the unconverged estimate.
  if(result.accepted)
    text<<" translation_m="<<(position(result.pose)-position(anchor)).norm()
        <<" rotation_rad="<<orientation(result.pose).angularDistance(orientation(center));
  return text.str();
}
}
RecoveryMatcher::RecoveryMatcher(const SparseVoxelMap& stable,const PoseEstimate& anchor,
    const VoxelSlamConfig& c)
    :anchor_(anchor),reference_(c.matching_map),search_(search_config(c.registration)),refine_(c.registration),
     patch_refine_(patch_config(c.registration)),
     maximum_rmse_m_(std::min(0.04,c.registration.max_rmse_m)) {
  for(const auto& [block_key,block]:stable.blocks()) {
    (void)block_key;
    for(const auto& cell:block.voxels) {
      if(cell.samples.empty())continue;
      const auto& point=cell.samples.back();
      if((Eigen::Vector3d(point.x_m,point.y_m,point.z_m)-position(anchor_)).norm()>c.maximum_range_m+1.0)continue;
      const auto key=reference_.voxel_key_for(point);
      if(!key)continue;
      if(!reference_.find_block(SparseVoxelMap::address_for(*key).block) &&
          reference_.block_count()>=std::min<size_t>(8000,c.max_matching_blocks)) {
        reference_.clear();reason_="stable_reference_budget_exceeded";return;
      }
      reference_.insert(point);
    }
  }
  (void)reference_.take_changes();
  ready_=reference_.voxel_count()>=c.minimum_scan_points;
  reason_=ready_?"stable_reference_ready":"insufficient_stable_reference";
}
const char* RecoveryMatcher::quality_failure(const RegistrationResult& r,const PoseEstimate& center,
                                            bool coarse_proposal) const {
  if(!r.accepted)return registration_failure(r.failure);
  // The bounded 1200-point search proposes basins; it cannot authorize a pose.
  // A sampling fluctuation near a quality limit must still get an independent
  // full-query refinement. The ordinary whole-view fit uses the tighter
  // limits here. A partial view also needs the two independent patch fits.
  const double minimum_overlap=coarse_proposal?.4:.5;
  const double maximum_rmse=coarse_proposal?std::min(.06,1.5*maximum_rmse_m_):maximum_rmse_m_;
  if(!r.query_count || r.correspondences<minimum_overlap*double(r.query_count))return "overlap";
  if(!std::isfinite(r.rmse_m) || r.rmse_m<0 || r.rmse_m>maximum_rmse)return "rmse";
  if(!std::isfinite(r.condition_number) || r.condition_number>10'000)return "condition";
  const double translation=(position(r.pose)-position(anchor_)).norm();
  if(!std::isfinite(translation) || translation>1.0)return "translation_bound";
  const double angle=orientation(r.pose).angularDistance(orientation(center));
  if(!std::isfinite(angle) || angle>.45)return "rotation_bound";
  return nullptr;
}
RecoveryMatch RecoveryMatcher::match(std::span<const sensors::LidarPoint> points,
    timesync::SensorTimestamp timestamp,std::optional<PoseEstimate> orientation_hint,
    std::optional<PoseEstimate> validated_hypothesis) const {
  RecoveryMatch out;
  if(!ready_){out.reason=reason_;return out;}
  PoseEstimate center=anchor_;
  bool used_hint=false;
  if(orientation_hint && orientation_hint->timestamp.nanoseconds==timestamp.nanoseconds &&
      orientation_hint->timestamp.source==timestamp.source) {
    auto q=orientation(*orientation_hint);
    const double squared_norm=q.squaredNorm();
    if(q.coeffs().allFinite() && std::isfinite(squared_norm) && squared_norm>1e-12) {
      q.normalize();
      center.qx=q.x();center.qy=q.y();center.qz=q.z();center.qw=q.w();used_hint=true;
    }
  }
  // The hint supplies orientation only; position and its search bound remain
  // anchored to the last accepted map pose. Its clock continuity is the caller's responsibility.
  std::vector<PoseEstimate> seeds(9,center);
  seeds[1].x_m+=.4;seeds[2].x_m-=.4;seeds[3].y_m+=.4;seeds[4].y_m-=.4;
  seeds[5].z_m+=.2;seeds[6].z_m-=.2;
  for(size_t i=7;i<9;++i){
    const auto q=Eigen::Quaterniond(Eigen::AngleAxisd(i==7?.15:-.15,Eigen::Vector3d::UnitZ()))*orientation(center);
    seeds[i].qx=q.x();seeds[i].qy=q.y();seeds[i].qz=q.z();seeds[i].qw=q.w();
  }
  std::optional<PoseEstimate> retained_seed;
  if(validated_hypothesis) {
    const auto& prior=*validated_hypothesis;
    auto q=orientation(prior);
    // A retained hypothesis is local to this loss/clock segment. In particular,
    // an older map pose or a future timestamp cannot stand in for a measured
    // recovery result. Its position never moves the original search bounds.
    if(prior.timestamp.source==timestamp.source && prior.timestamp.source==anchor_.timestamp.source &&
        prior.segment_id==anchor_.segment_id &&
        prior.timestamp.nanoseconds>anchor_.timestamp.nanoseconds &&
        prior.timestamp.nanoseconds<timestamp.nanoseconds &&
        timestamp.nanoseconds-prior.timestamp.nanoseconds<=2'500'000'000ULL &&
        position(prior).allFinite() && q.coeffs().allFinite() &&
        std::isfinite(q.squaredNorm()) && q.squaredNorm()>1e-12 &&
        (position(prior)-position(anchor_)).norm()<=1.0) {
      retained_seed=prior;
      q=used_hint?orientation(center):q.normalized();
      retained_seed->qx=q.x();retained_seed->qy=q.y();
      retained_seed->qz=q.z();retained_seed->qw=q.w();
      retained_seed->timestamp=timestamp;
      seeds.push_back(*retained_seed);
    }
  }
  std::vector<RegistrationResult> candidates;
  std::optional<RegistrationResult> best_diagnostic;
  // Evaluate every seed, including when the first pose looks excellent. A
  // repeated room can have several independently observable, low-residual fits.
  for(auto seed:seeds){
    seed.timestamp=timestamp;
    auto result=search_.align(points,seed,reference_);
    if(!best_diagnostic || better_diagnostic(result,*best_diagnostic))best_diagnostic=result;
    if(!quality_failure(result,center,true))candidates.push_back(std::move(result));
  }
  if(candidates.empty() && !retained_seed) {
    if(best_diagnostic)out.registration=*best_diagnostic;
    const auto gate=quality_failure(out.registration,center);
    out.reason=diagnostic("no_strict_local_alignment",gate?gate:"unknown",out.registration,anchor_,center,used_hint);
    return out;
  }
  std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.rmse_m<b.rmse_m;});
  // Several seeds normally converge to the same basin. Refine one measured
  // representative per basin, not all nine seeds. An unresolved fourth basin
  // is rejected rather than silently dropped to meet the bounded work budget.
  std::vector<RegistrationResult> hypotheses;
  for(const auto& candidate:candidates) {
    if(std::any_of(hypotheses.begin(),hypotheses.end(),[&](const auto& existing){
         return !distinct(existing.pose,candidate.pose);
       }))continue;
    hypotheses.push_back(candidate);
    if(hypotheses.size()>3) {
      out.registration=candidates.front();
      out.ambiguous=true;out.reason="ambiguous_local_hypotheses";return out;
    }
  }
  std::vector<RegistrationResult> refined_candidates;
  std::vector<RegistrationResult> partial_views;
  std::optional<RegistrationResult> best_refinement;
  const char* best_refinement_gate=nullptr;
  const auto refine=[&](const PoseEstimate& seed,bool enforce_basin) {
    auto refined=refine_.align(points,seed,reference_);
    const char* gate=quality_failure(refined,center);
    // Refinement of an accepted coarse hypothesis may not jump to another
    // basin. A retained seed is a previous-time pose, not a current match, and
    // must instead pass the normal correction and original-anchor bounds.
    if(!gate && enforce_basin && distinct(refined.pose,seed))gate="refinement_changed_hypothesis";
    if(!best_refinement || better_diagnostic(refined,*best_refinement)) {
      best_refinement=refined;best_refinement_gate=gate;
    }
    if(!gate)refined_candidates.push_back(std::move(refined));
    else if (refined.accepted && overlap(refined)<.5 && !quality_failure(refined,center,true) &&
             (!enforce_basin || !distinct(refined.pose,seed))) {
      partial_views.push_back(std::move(refined));
    }
  };
  for(const auto& hypothesis:hypotheses)refine(hypothesis.pose,true);
  // A 1200-query search can lose support that the complete 2500-query view
  // retains. Recheck a fresh, previously validated seed at full resolution;
  // it still has to earn every correspondence in this independent scan.
  if(retained_seed)refine(*retained_seed,false);
  bool used_patches=false;
  const char* patch_failure=nullptr;
  if(refined_candidates.empty() && !partial_views.empty()) {
    const auto sets=partition_view(points);
    for(const auto& proposal:partial_views) {
      std::array<RegistrationResult,2> matches;
      bool supported=true;
      for(size_t i=0;i<sets.size();++i) {
        auto& r=matches[i];
        // Fit the first set, then independently re-associate and solve the
        // held-out set at the proposed pose. A shift on unseen patches vetoes
        // the fit, even when the aggregate RMS is excellent.
        const auto& origin=i ? matches[0].pose : proposal.pose;
        r=patch_refine_.align_stable(sets[i],origin,reference_);
        if(r.failure==RegistrationFailure::DidNotConverge || r.failure==RegistrationFailure::ExcessiveResidual)
          r=patch_refine_.align(sets[i],origin,reference_);
        // Hash whole spatial patches rather than individual returns: repeated
        // points on one patch cannot validate their own foreground alignment.
        const char* gate=quality_failure(r,center,true);
        if(!gate && (r.correspondences<200 || r.reference_regions<16 || r.effective_correspondences<120))
          gate="insufficient_spatial_support";
        if(!gate && distinct(r.pose,proposal.pose))gate="changed_hypothesis";
        if(gate){patch_failure=gate;supported=false;break;}
      }
      if(!supported)continue;
      const auto& fit=matches[0];const auto& check=matches[1];
      if((position(fit.pose)-position(check.pose)).norm()>.025 ||
          orientation(fit.pose).angularDistance(orientation(check.pose))>.015) {
        patch_failure="independent_poses_disagree";
        continue;
      }
      refined_candidates.push_back(fit);
    }
    used_patches=!refined_candidates.empty();
  }
  if(refined_candidates.empty()) {
    if(best_refinement) {
      out.registration=*best_refinement;
      out.reason=diagnostic("strict_refinement_rejected",
          best_refinement_gate?best_refinement_gate:"unknown",out.registration,anchor_,center,used_hint);
    } else if(best_diagnostic) {
      out.registration=*best_diagnostic;
      const auto gate=quality_failure(out.registration,center);
      out.reason=diagnostic("no_strict_local_alignment",gate?gate:"unknown",out.registration,anchor_,center,used_hint);
    }
    if(patch_failure)out.reason+=" partial_view_gate="+std::string(patch_failure);
    return out;
  }
  std::sort(refined_candidates.begin(),refined_candidates.end(),[](const auto& a,const auto& b){
    return a.rmse_m<b.rmse_m;
  });
  const auto& best=refined_candidates.front();
  out.registration=best;
  for(size_t i=1;i<refined_candidates.size();++i) {
    const auto& other=refined_candidates[i];
    if(distinct(best.pose,other.pose) && other.rmse_m<=best.rmse_m+.005 &&
        other.correspondences>=.9*double(best.correspondences)) {
      out.ambiguous=true;out.reason="ambiguous_local_hypotheses";return out;
    }
  }
  out.registration.pose.timestamp=timestamp;
  out.accepted=true;
  out.reason=used_patches?"unique_local_alignment_validated_on_independent_patches":"unique_strict_local_alignment";
  return out;
}
} // namespace atlas::slam

#include "StructuralReferenceService.hpp"
#include "LiveMapCorrection.hpp"
#include "../../../config/models/structural_patch_v1/structural_patch_mlp.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <atlas/slam/SparseVoxelMap.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace atlas::slam {
namespace {
using V = Eigen::Vector3d;
V position(const PoseEstimate& p) { return {p.x_m,p.y_m,p.z_m}; }
Eigen::Quaterniond rotation(const PoseEstimate& p) { return {p.qw,p.qx,p.qy,p.qz}; }
constexpr uint64_t candidate_timeout_ns=15'000'000'000ULL;
const char* sector_pose_difference(const PoseEstimate& original,const PoseEstimate& observed) {
  const double distance=(position(observed)-position(original)).norm();
  const double angle=rotation(observed).angularDistance(rotation(original));
  if(!std::isfinite(distance) || !std::isfinite(angle))return "la pose recuperada no es válida";
  if(distance>.45)return "la posición se apartó más de 45 cm";
  if(angle>20.*std::numbers::pi/180.)return "la orientación se apartó más de 20°";
  return nullptr;
}
V origin(const geometry::Surface& s) { return {s.origin[0],s.origin[1],s.origin[2]}; }
V normal(const geometry::Surface& s) { return {s.axes[6],s.axes[7],s.axes[8]}; }
double wall_probability(const geometry::Surface& surface, const geometry::GeometrySnapshot& scene,
                        const ReferenceObservation& observation) {
  if (surface.vertices.size()<3 || observation.points.empty()) return 0.;
  V center=V::Zero(); for(const auto& p:surface.vertices) center+=V(p[0],p[1],p[2]);
  center/=surface.vertices.size(); Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
  double lo=1e100,hi=-1e100,radius=0.;
  for(const auto& p:surface.vertices) {
    const V d=V(p[0],p[1],p[2])-center; covariance.noalias()+=d*d.transpose();
    lo=std::min(lo,double(p[2]));hi=std::max(hi,double(p[2]));
    radius=std::max(radius,(V(p[0],p[1],p[2])-origin(surface)).head<2>().norm());
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance/surface.vertices.size());
  if(eig.info()!=Eigen::Success) return 0.;
  std::vector<double> z; z.reserve(observation.points.size());
  for(const auto& p:observation.points)z.push_back(p.z_m);
  std::sort(z.begin(),z.end());
  const double z05=z[size_t(.05*(z.size()-1))], z95=z[size_t(.95*(z.size()-1))];
  double above=0,below=0;
  for(const auto& other:scene.surfaces) {
    if(std::abs(normal(other).z())>.25 || other.area_m2<.15 || other.support_count<80)continue;
    double r=0,top=-1e100,bottom=1e100;
    for(const auto& p:other.vertices) {
      r=std::max(r,(V(p[0],p[1],p[2])-origin(other)).head<2>().norm());
      top=std::max(top,double(p[2]));bottom=std::min(bottom,double(p[2]));
    }
    if((origin(other)-origin(surface)).head<2>().norm()>radius+r+.5)continue;
    above=std::max(above,top-surface.origin[2]);below=std::max(below,double(surface.origin[2])-bottom);
  }
  // Same raw feature contract as the exported local MLP. It proposes only;
  // all stability/observability gates below are independent geometric checks.
  const std::array<double,12> features{std::abs(normal(surface).z()),std::log1p(surface.area_m2),
    std::log1p(surface.support_count),surface.rmse_m,
    std::log1p(std::sqrt(std::max(0.,12*eig.eigenvalues()[2]))),
    std::log1p(std::sqrt(std::max(0.,12*eig.eigenvalues()[1]))),hi-lo,
    (surface.origin[2]-z05)/std::max(z95-z05,.5),z95-z05,above,below,
    observation.gravity_aligned?1.:0.};
  const auto prediction=learning::predict_structural_patch(features);
  return prediction.valid?prediction.probabilities[1]:0.;
}
std::array<double,3> array(const V& v) {return {v.x(),v.y(),v.z()};}
double plane_distance(const StructuralReferenceRecord& record, const geometry::Surface& wall) {
  const V n(record.wall_normal[0],record.wall_normal[1],record.wall_normal[2]);
  return std::abs(n.dot(origin(wall))+record.wall_offset_m);
}
// Thin measured vertical faces can belong to square pillars. The MLP was not
// trained to label pillars; keep the accepted primitive a surface, with its
// actual measured extent and support. A curved object needs usable planar faces.
bool narrow_vertical_face(const geometry::Surface& surface) {
  if (surface.vertices.size() < 3 || surface.area_m2 < .20) return false;
  const V tangent = V::UnitZ().cross(normal(surface)).normalized();
  double low = 1e100, high = -1e100, bottom = 1e100, top = -1e100;
  for (const auto& v : surface.vertices) {
    const double side = tangent.dot(V(v[0],v[1],v[2]));
    low = std::min(low, side); high = std::max(high, side);
    bottom = std::min(bottom, double(v[2])); top = std::max(top, double(v[2]));
  }
  return high-low >= .14 && high-low <= .9 && top-bottom >= .7;
}
struct PatchExtent {
  explicit PatchExtent(const geometry::Surface& surface)
      : center(origin(surface)), u(surface.axes[0],surface.axes[1],surface.axes[2]),
        v(surface.axes[3],surface.axes[4],surface.axes[5]), n(normal(surface)) {
    for(const auto& corner:surface.vertices) {
      const V delta=V(corner[0],corner[1],corner[2])-center;
      u_min=std::min(u_min,u.dot(delta));u_max=std::max(u_max,u.dot(delta));
      v_min=std::min(v_min,v.dot(delta));v_max=std::max(v_max,v.dot(delta));
    }
  }
  bool contains(const V& point) const {
    const V d=point-center;
    return std::abs(n.dot(d))<.025 && u.dot(d)>=u_min-.05 && u.dot(d)<=u_max+.05 &&
           v.dot(d)>=v_min-.05 && v.dot(d)<=v_max+.05;
  }
  V center,u,v,n;
  double u_min=1e100,u_max=-1e100,v_min=1e100,v_max=-1e100;
};

bool has_revisit_geometry(const StructuralReferenceRecord& record) {
  return record.observability_rank == 3 ||
         ((record.observability_rank == 1 || record.observability_rank == 2) &&
          record.planes.size() >= record.observability_rank);
}

bool has_floor(const StructuralReferenceRecord& record) {
  return std::any_of(record.planes.begin(),record.planes.end(),[](const auto& p){return p.floor;});
}
bool has_two_walls(const StructuralReferenceRecord& record) {
  return std::count_if(record.planes.begin(),record.planes.end(),[](const auto& p){return !p.floor;})>=2;
}
const char* partial_geometry(const StructuralReferenceRecord& record) {
  const bool ground=has_floor(record);
  if (ground && record.planes.size()>2) return "Suelo y dos caras verticales con independencia limitada";
  if (ground) return "Suelo y una cara vertical";
  return record.observability_rank == 2 ? "Dos caras verticales" : "Una cara vertical";
}
}

bool ReferenceWallSupport::contains(const SparseVoxelMap& canvas, const MapPoint& point) const {
  const auto key = canvas.voxel_key_for(point);
  if (!key) return false;
  const auto found = cells.find(*key);
  if (found == cells.end()) return false;
  for (size_t i = 0; i < planes.size(); ++i) {
    const auto& p = planes[i];
    if ((found->second & (1U << i)) &&
        std::abs(p[0]*point.x_m + p[1]*point.y_m + p[2]*point.z_m + p[3]) <= .025) return true;
  }
  return false;
}

StructuralReferenceTracker::StructuralReferenceTracker(std::optional<double> wall_voxel_size) {
  if (wall_voxel_size) wall_grid_.emplace(SparseVoxelMapConfig{.voxel_size_m=*wall_voxel_size});
}

std::shared_ptr<const ReferenceWallSupport> StructuralReferenceTracker::wall_support(
    const StructuralReferenceStatus& expected) const {
  if (status_.stage != ReferenceStage::Holding || expected.stage != ReferenceStage::Holding ||
      !expected.reference_id || status_.reference_id != expected.reference_id ||
      status_.timestamp_ns != expected.timestamp_ns) return {};
  return wall_support_;
}

void StructuralReferenceTracker::update_wall_support(const ReferenceObservation& observation,
    const geometry::Surface& primary, const geometry::Surface* secondary, const geometry::Surface* floor) {
  if (!wall_grid_) return;
  auto support = std::make_shared<ReferenceWallSupport>();
  const auto for_each_cell = [&](const geometry::Surface& surface, auto visit) {
    for (size_t index : surface.support_indices) {
      if (index >= observation.points.size()) continue;
      if (const auto key = wall_grid_->voxel_key_for(observation.points[index])) visit(*key);
    }
  };
  const auto add_wall = [&](const geometry::Surface& wall, size_t slot) {
    const auto n = normal(wall);
    support->planes[slot] = {n.x(), n.y(), n.z(), -n.dot(origin(wall))};
    for_each_cell(wall, [&](const auto& key) { support->cells[key] |= uint8_t(1U << slot); });
  };
  add_wall(primary, 0);
  if (secondary) add_wall(*secondary, 1);
  // Ambiguous wall/floor junction cells retain their original appearance.
  if (floor) for_each_cell(*floor, [&](const auto& key) { support->cells.erase(key); });
  wall_support_ = std::move(support);
}

bool StructuralReferenceTracker::HeldPlane::matches(const geometry::Surface& surface) const {
  const V n(normal.data()), observed_normal(surface.axes[6],surface.axes[7],surface.axes[8]);
  return std::abs(n.dot(observed_normal)) > .998 && std::abs(n.dot(origin(surface)) + offset_m) < .035 &&
         (origin(surface)-V(center.data())).norm() <= .75;
}

void StructuralReferenceTracker::clear_candidate() {
  wall_support_.reset();
  hold_pose_.reset();sector_pose_.reset();observations_=0;
  hold_planes_.clear();hold_points_.clear();last_valid_ns_=held_ns_=0;paused_=false;reframe_permitted_=false;
  secondary_face_.reset();extending_id_=0;
  status_.guidance=ReferenceGuidance::None;status_.secondary_views=0;
  status_.guidance_target.reset();status_.guidance_target_timestamp_ns=0;
}

bool StructuralReferenceTracker::SecondaryFace::matches(const geometry::Surface& surface) const {
  const V n=normal(surface), c=origin(surface);
  return std::all_of(planes.begin(),planes.begin()+views,[&](const HeldPlane& p) {
    return p.matches(surface) && std::abs(n.dot(V(p.center.data())-c))<.035;
  });
}

void StructuralReferenceTracker::observe_secondary(const geometry::Surface& surface,
                                                   const ReferenceObservation& observation) {
  const uint64_t now=observation.pose.timestamp.nanoseconds;
  const PatchExtent patch(surface);
  // A contradictory eligible face starts its own evidence instead of inheriting
  // votes from a different wall, even if both fit the same primary and floor.
  if (secondary_face_ && !secondary_face_->matches(surface)) secondary_face_.reset();
  const V reference_normal = secondary_face_ ? V(secondary_face_->planes[0].normal.data()) : patch.n;
  const V reference_center = secondary_face_ ? V(secondary_face_->planes[0].center.data()) : patch.center;
  if (secondary_face_ && now-secondary_face_->last_ns<2'000'000'000ULL) return;
  const V side=V::UnitZ().cross(reference_normal).normalized();
  auto uv_cell=[&](const Eigen::Vector2d& uv)->VoxelKey {
    return {int32_t(std::floor(uv.x()/.18)),int32_t(std::floor(uv.y()/.18)),0};
  };
  std::unordered_set<VoxelKey,VoxelKeyHash> mesh_cells;
  // LiveGeometry triangulates hulls of individual occupied 20 cm cells.
  // An empty cell inside the large bounding rectangle cannot supply a vote.
  for(const auto index:surface.indices) {
    if(index>=surface.vertices.size())return;
    const auto& v=surface.vertices[index];
    const V d=V(v[0],v[1],v[2])-reference_center;
    mesh_cells.insert(uv_cell({side.dot(d),d.z()}));
  }
  std::unordered_set<VoxelKey,VoxelKeyHash> footprint;
  std::vector<const MapPoint*> samples;
  Eigen::Vector2d sum=Eigen::Vector2d::Zero();
  Eigen::Matrix2d product=Eigen::Matrix2d::Zero();
  for (const auto& point:observation.points) {
    const V p(point.x_m,point.y_m,point.z_m);
    if (!patch.contains(p)) continue;
    const V d=p-reference_center;
    const Eigen::Vector2d uv(side.dot(d),d.z());
    const auto cell=uv_cell(uv);
    if (!mesh_cells.empty() && !mesh_cells.contains(cell))continue;
    footprint.insert(cell);
    sum+=uv;product.noalias()+=uv*uv.transpose();
    samples.push_back(&point);
  }
  if(footprint.size()<6 || samples.size()<18)return;
  const double count=double(samples.size());
  const Eigen::Matrix2d covariance=product/count-(sum/count)*(sum/count).transpose();
  if(covariance.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff()<.03*.03)return;
  if (secondary_face_) {
    auto& common=secondary_face_->common_cells;
    const size_t largest=std::max(secondary_face_->largest_footprint,footprint.size());
    const auto shared=std::count_if(common.begin(),common.end(),[&](const auto& cell){return footprint.contains(cell);});
    // Use actual occupied cells in a fixed tangential frame. Similar normals
    // and nearby centroids alone can join disjoint faces on separate pillars.
    if(shared<6 || double(shared)<.35*largest) {
      secondary_face_.reset();
      // Retry this independent observation as the first of a new patch. Its
      // footprint must be expressed in its own frame for the following votes.
      observe_secondary(surface,observation);
      return;
    }
    if (secondary_face_->views>=3) {secondary_face_->last_ns=now;return;}
    std::erase_if(common,[&](const auto& cell){return !footprint.contains(cell);});
    secondary_face_->largest_footprint=largest;
  } else {
    secondary_face_.emplace();
    secondary_face_->largest_footprint=footprint.size();
    secondary_face_->common_cells=std::move(footprint);
    secondary_face_->first_ns=now;
  }
  const size_t take=std::min(samples.size(),size_t{500});
  for(size_t i=0;i<take;++i)secondary_face_->points.push_back(*samples[i*samples.size()/take]);
  secondary_face_->planes[secondary_face_->views]={array(patch.n),array(patch.center),-patch.n.dot(patch.center)};
  ++secondary_face_->views;
  secondary_face_->last_ns=now;
}

void StructuralReferenceTracker::guide(bool floor, bool second, const geometry::Surface* hint, uint64_t time) {
  status_.secondary_views=secondary_face_?secondary_face_->views:(second?3U:0U);
  status_.guidance=second ? (floor?ReferenceGuidance::None:ReferenceGuidance::Floor) :
                      (floor?ReferenceGuidance::SecondWall:ReferenceGuidance::FloorAndWall);
  status_.guidance_target.reset();status_.guidance_target_timestamp_ns=0;
  if (!second && secondary_face_) {
    status_.guidance_target=secondary_face_->planes[0].center;
    status_.guidance_target_timestamp_ns=secondary_face_->first_ns;
  } else if (!second && hint) {
    status_.guidance_target=array(origin(*hint));status_.guidance_target_timestamp_ns=time;
  }
}
void StructuralReferenceTracker::invalidate(uint64_t timestamp_ns) {
  clear_candidate();
  status_.stage=ReferenceStage::Suspended;status_.held_seconds=0;
  status_.reference_id=0;
  status_.timestamp_ns=std::max(status_.timestamp_ns,timestamp_ns);
  status_.message="Espera seguimiento fiable y gravedad válida para capturar una referencia";
}
void StructuralReferenceTracker::pause(uint64_t now, ReferenceMotionIssue issue) {
  const bool aiming=status_.guidance!=ReferenceGuidance::None;
  status_.guidance=ReferenceGuidance::None;status_.secondary_views=0;
  status_.guidance_target.reset();status_.guidance_target_timestamp_ns=0;
  status_.timestamp_ns=std::max(status_.timestamp_ns,now);
  if (hold_pose_ && now>last_valid_ns_ && now-last_valid_ns_>candidate_timeout_ns) {
    clear_candidate();status_.stage=ReferenceStage::Searching;status_.reference_id=0;status_.held_seconds=0;
    status_.message="El sector candidato caducó tras 15 s sin evidencia válida. Busca una nueva cara vertical";
    return;
  }
  if (!hold_pose_) {
    status_.stage=ReferenceStage::Suspended;status_.reference_id=0;status_.held_seconds=0;
    status_.message=reference_motion_message(issue);
    return;
  }
  if (!paused_) reframe_permitted_=(aiming || (secondary_face_ && secondary_face_->views<3)) &&
      (issue==ReferenceMotionIssue::Rotation || issue==ReferenceMotionIssue::AngularSpeed ||
       issue==ReferenceMotionIssue::AngularVibration || issue==ReferenceMotionIssue::Movement);
  if (issue==ReferenceMotionIssue::FrameGap || issue==ReferenceMotionIssue::ImuCoverage)
    reframe_permitted_=false;
  paused_=true;
  status_.stage=ReferenceStage::Candidate;
  status_.held_seconds=std::min(status_.required_seconds,float(held_ns_*1e-9));
  status_.message=std::string(reference_motion_message(issue))+".\nRetoma el sector dentro de los 15 s desde la última observación válida";
}
void StructuralReferenceTracker::resume_local_tracking(const PoseEstimate& recovered) {
  reframe_permitted_=false;
  if(!hold_pose_)return;
  const auto time=recovered.timestamp.nanoseconds;
  status_.timestamp_ns=std::max(status_.timestamp_ns,time);
  const char* reason=sector_pose_difference(*sector_pose_,recovered);
  if(!paused_ || recovered.state!=TrackingState::Tracking)reason="faltó una recuperación local fiable";
  else if(recovered.timestamp.source==timesync::ClockSource::Unknown ||
          recovered.timestamp.source!=sector_pose_->timestamp.source)reason="el reloj de adquisición cambió o es desconocido";
  else if(time<=last_valid_ns_)reason="la observación no es posterior a la anterior";
  else if(time-last_valid_ns_>candidate_timeout_ns)reason="pasaron más de 15 s sin observaciones válidas";
  if(reason) {
    clear_candidate();status_.stage=ReferenceStage::Searching;status_.reference_id=0;status_.held_seconds=0;
    status_.message=std::string("Sector candidato descartado porque ")+reason;
    return;
  }
  // The engine verified the map frame across this particular local recovery.
  // Keep the hold paused until new independent geometry verifies every plane.
  hold_pose_->segment_id=sector_pose_->segment_id=recovered.segment_id;
  status_.stage=ReferenceStage::Candidate;
  status_.message="Seguimiento local recuperado en el mismo sector. Comprobando de nuevo las superficies";
}
void StructuralReferenceTracker::consume(const ReferenceObservation& observation,
                                         const geometry::GeometrySnapshot& scene) {
  const auto& pose=observation.pose;const auto now=pose.timestamp.nanoseconds;
  if(now<=last_timestamp_)return; // repeated snapshots cannot confirm anything
  if((!paused_ && last_timestamp_ && now-last_timestamp_>2'500'000'000ULL) ||
     (paused_ && now>last_valid_ns_ && now-last_valid_ns_>candidate_timeout_ns))
    pause(now,ReferenceMotionIssue::FrameGap);
  last_timestamp_=now;status_.timestamp_ns=now;
  if(pose.state!=TrackingState::Tracking || !observation.gravity_aligned) {invalidate();return;}
  if (sector_pose_ && (pose.segment_id!=sector_pose_->segment_id ||
      pose.timestamp.source!=sector_pose_->timestamp.source)) clear_candidate();
  if(hold_pose_ && (!observation.imu_stationary || observation.motion_issue!=ReferenceMotionIssue::None)) {
    pause(now,observation.motion_issue==ReferenceMotionIssue::None?ReferenceMotionIssue::Movement:observation.motion_issue);
    return;
  }
  const geometry::Surface* candidate=nullptr;double probability=0;
  bool candidate_is_held=false;
  bool nearby_wall=false;
  for(const auto& s:scene.surfaces) {
    if(s.kind!=geometry::SurfaceKind::Vertical || s.support_count<80 ||
       s.rmse_m>.025 || std::abs(normal(s).z())>.15)continue;
    const bool narrow=narrow_vertical_face(s);
    if(s.area_m2<.7 && !narrow)continue;
    const double distance=std::abs(normal(s).dot(position(pose)-origin(s)));
    const double p=wall_probability(s,scene,observation);
    if(p<.5 && !narrow)continue;
    if(distance<.85) {nearby_wall=true;continue;}
    if(distance>6.)continue;
    const bool same_held=hold_pose_ && std::abs(V(hold_normal_[0],hold_normal_[1],hold_normal_[2]).dot(normal(s)))>.998 &&
        std::abs(V(hold_normal_[0],hold_normal_[1],hold_normal_[2]).dot(origin(s))+hold_offset_)<.035 &&
        (origin(s)-V(hold_center_.data())).norm()<=.75;
    // Preserve the tracked plane while it remains supported; small changes of
    // measured area must not switch between two walls and restart every hold.
    if(!candidate || (same_held && !candidate_is_held) ||
       (same_held==candidate_is_held && s.area_m2>candidate->area_m2)) {
      candidate=&s;probability=p;candidate_is_held=same_held;
    }
  }
  if(!candidate) {
    if(hold_pose_) {pause(now,ReferenceMotionIssue::MissingGeometry);return;}
    clear_candidate();
    status_.held_seconds=0;status_.reference_id=0;status_.stage=ReferenceStage::Searching;
    status_.message=nearby_wall
        ?"Pared candidata demasiado cerca: aléjate hasta 1 m o más y conserva vista del suelo"
        :"Busca una pared o cara plana de pilar a 1 m o más, con el suelo visible";return;
  }
  const V n=normal(*candidate);const double offset=-n.dot(origin(*candidate));
  const V projection=position(pose)-n*(n.dot(position(pose))+offset);
  // Projecting the operator onto a small off-axis pillar face can land well
  // outside the actual patch. Keep its marker inside the measured footprint.
  const V proposed_origin=PatchExtent(*candidate).contains(projection)?projection:origin(*candidate);
  const V proposed_x=V::UnitZ().cross(n).normalized(),proposed_y=n.cross(proposed_x);
  std::vector<const geometry::Surface*> stable_planes{candidate};
  Eigen::Matrix3d gram=n*n.transpose();
  bool floor=false;
  const geometry::Surface* ground=nullptr;
  const geometry::Surface* secondary=nullptr;
  const geometry::Surface* hint=nullptr;
  const auto retained_plane=[&](const geometry::Surface& surface) {
    return (secondary_face_ && secondary_face_->matches(surface)) ||
        std::any_of(hold_planes_.begin(),hold_planes_.end(),[&](const auto& plane){return plane.matches(surface);});
  };
  const auto prefer=[&](const geometry::Surface& surface,const geometry::Surface* selected,bool stronger) {
    if(!selected)return true;
    const bool retained=retained_plane(surface);
    return retained!=retained_plane(*selected)?retained:stronger;
  };
  for(const auto& s:scene.surfaces) {
    if(&s==candidate || s.support_count<80 || s.rmse_m>.025)continue;
    const V sn=normal(s);
    // A horizontal surface must lie below the scanner; tables remain a possible
    // geometric reference but never establish surveyed floor semantics.
    const bool horizontal=s.kind==geometry::SurfaceKind::Horizontal && s.area_m2>=.5 &&
        std::abs(sn.z())>.985 && s.origin[2]<pose.z_m-.25;
    const bool independent_wall=s.kind==geometry::SurfaceKind::Vertical && std::abs(sn.z())<.15 &&
        std::abs(sn.dot(n))<.85 && s.vertices.size()>=3;
    const bool second_wall=independent_wall && (s.area_m2>=.5 || narrow_vertical_face(s));
    if(independent_wall && s.area_m2>=.15 && prefer(s,hint,!hint || s.area_m2>hint->area_m2))hint=&s;
    if(horizontal && prefer(s,ground,!ground || s.origin[2]<ground->origin[2])) ground=&s;
    if(second_wall && prefer(s,secondary,!secondary || s.area_m2>secondary->area_m2)) secondary=&s;
  }
  if(secondary)stable_planes.push_back(secondary);
  if(ground){stable_planes.push_back(ground);floor=true;}
  for(size_t i=1;i<stable_planes.size();++i){const V sn=normal(*stable_planes[i]);gram+=sn*sn.transpose();}
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(gram);
  status_.observability_rank=uint32_t((eig.eigenvalues().array()>.15).count());
  if(!floor)status_.observability_rank=std::min(status_.observability_rank,2U);
  uint32_t upgrade_id=0;
  // Re-observation means geometric consistency in the existing local map;
  // it is not an independent proof against global drift.
  for(auto& record:records_) {
    const V rn(record.wall_normal[0],record.wall_normal[1],record.wall_normal[2]);
    const V ro(record.origin[0],record.origin[1],record.origin[2]);
    if(std::abs(rn.dot(n))>.998 && plane_distance(record,*candidate)<.04 &&
        std::abs(pose.z_m-record.capture_pose.z_m)<1.25 &&
        (ro-origin(*candidate)).norm()<3. && (position(pose)-position(record.capture_pose)).norm()<4.) {
      const bool new_surface=record.observability_rank<3 &&
          ((ground && !has_floor(record)) || (secondary && !has_two_walls(record)));
      if(record.observability_rank<status_.observability_rank || extending_id_==record.id || new_surface) {
        if (record.capture_pose.segment_id != pose.segment_id ||
            record.capture_pose.timestamp.source != pose.timestamp.source) continue;
        upgrade_id=record.id;break;
      }
      record.last_seen_timestamp_ns=now;status_.reference_id=record.id;status_.origin=record.origin;status_.axes=record.axes;
      status_.stage=ReferenceStage::Revisit;status_.held_seconds=status_.required_seconds;
      status_.observability_rank=record.observability_rank;
      status_.message="Referencia reobservada: geometría compatible en el mapa local";
      clear_candidate();
      guide(has_floor(record),has_two_walls(record),hint,now);
      return;
    }
  }
  // Reject a blocked save before starting the stability bar. Otherwise a nearby
  // reference or the record limit leaves Holding at 100% indefinitely.
  const bool limit_reached=!upgrade_id && records_.size()>=64;
  const bool nearby_reference=!upgrade_id && std::any_of(records_.begin(),records_.end(),[&](const auto& r){
    return (position(r.capture_pose)-position(pose)).norm()<2. &&
        std::abs(r.capture_pose.z_m-pose.z_m)<1.;
  });
  if(limit_reached || nearby_reference) {
    clear_candidate();
    status_.stage=ReferenceStage::Candidate;status_.reference_id=0;status_.held_seconds=0;
    status_.message=limit_reached
        ?"Límite de 64 referencias alcanzado; se conservan las anteriores"
        :"Referencia cercana ya guardada; continúa hacia otra habitación";
    return;
  }
  bool discarded=false;
  if(hold_pose_) {
    const bool guided_turn=paused_ && reframe_permitted_ &&
        (position(pose)-position(*sector_pose_)).norm()<=.12 &&
        rotation(pose).angularDistance(rotation(*sector_pose_))<=std::numbers::pi/3.;
    const bool same_sector=candidate_is_held && (!sector_pose_difference(*sector_pose_,pose) || guided_turn);
    const bool same_support=!paused_ || std::all_of(hold_planes_.begin(),hold_planes_.end(),[&](const auto& plane) {
      return std::any_of(stable_planes.begin(),stable_planes.end(),[&](const auto* s){return plane.matches(*s);});
    });
    const bool reobserved_secondary=!paused_ || !secondary_face_ ||
        (secondary && secondary_face_->matches(*secondary)) ||
        (!secondary && guided_turn && secondary_face_->views<3);
    if(!same_sector || !same_support || !reobserved_secondary) {
      clear_candidate();discarded=true;
    } else if(guided_turn) {
      sector_pose_->qw=pose.qw;sector_pose_->qx=pose.qx;sector_pose_->qy=pose.qy;sector_pose_->qz=pose.qz;
    } else if(!paused_) {
      const auto issue=reference_pose_motion(*hold_pose_,pose);
      if(issue!=ReferenceMotionIssue::None){pause(now,issue);return;}
    }
  }
  status_.reference_id=upgrade_id?upgrade_id:uint32_t(records_.size()+1);
  status_.origin=array(proposed_origin);
  status_.axes={proposed_x.x(),proposed_x.y(),proposed_x.z(),proposed_y.x(),proposed_y.y(),proposed_y.z(),n.x(),n.y(),n.z()};
  status_.wall_probability=float(probability);
  if(!observation.imu_stationary || observation.motion_issue!=ReferenceMotionIssue::None) {
    status_.guidance=ReferenceGuidance::None;status_.secondary_views=0;
    status_.guidance_target.reset();status_.guidance_target_timestamp_ns=0;
    status_.stage=ReferenceStage::Candidate;status_.held_seconds=0;
    status_.message=reference_motion_message(observation.motion_issue);
    return;
  }
  const bool resumed=paused_;
  if(!hold_pose_) {
    hold_pose_=sector_pose_=pose;hold_normal_=array(n);hold_center_=array(origin(*candidate));hold_offset_=offset;
    for(const auto* s:stable_planes) {
      if(s==secondary)continue;
      const V sn=normal(*s);hold_planes_.push_back({array(sn),array(origin(*s)),-sn.dot(origin(*s))});
    }
  } else if(paused_) hold_pose_=pose;
  else held_ns_+=now-last_valid_ns_;
  paused_=false;reframe_permitted_=false;last_valid_ns_=now;
  extending_id_=upgrade_id;
  if(secondary_face_ && now-(secondary_face_->views<3?secondary_face_->first_ns:secondary_face_->last_ns)>candidate_timeout_ns)
    secondary_face_.reset();
  if(secondary)observe_secondary(*secondary,observation);
  bool secondary_confirmed=secondary_face_ && secondary_face_->views>=3;
  // The primary and floor must continue to be observed throughout the hold.
  std::erase_if(hold_planes_,[&](const auto& p){
    return std::none_of(stable_planes.begin(),stable_planes.end(),[&](const auto* s){return p.matches(*s);});
  });
  gram.setZero();floor=false;
  for(const auto& p:hold_planes_) {
    const V pn(p.normal.data());gram+=pn*pn.transpose();floor|=std::abs(pn.z())>.985;
  }
  if(secondary_confirmed) {
    const V sn(secondary_face_->planes[0].normal.data());gram+=sn*sn.transpose();
  }
  eig.compute(gram);
  status_.observability_rank=uint32_t((eig.eigenvalues().array()>.15).count());
  if(!floor)status_.observability_rank=std::min(status_.observability_rank,2U);
  if(secondary_confirmed && floor && status_.observability_rank<3) {
    // A nearly parallel face can pass the pairwise angle cutoff yet leave the
    // three-plane system poorly conditioned. Keep the measured wall and floor.
    secondary_confirmed=false;secondary_face_.reset();hint=nullptr;
  }
  guide(floor,secondary_confirmed,hint,now);
  // Keep a bounded, distributed sample from every independent observation.
  // Rank/plane consistency above still controls whether it can aid recovery.
  const size_t sample_stride=std::max<size_t>(1,(observation.points.size()+499)/500);
  for(size_t i=observations_%sample_stride;i<observation.points.size() && hold_points_.size()<16000;i+=sample_stride)
    hold_points_.push_back(observation.points[i]);
  ++observations_;status_.stage=ReferenceStage::Holding;
  status_.held_seconds=std::min(status_.required_seconds,float(held_ns_*1e-9));
  if(discarded)status_.message="Sector candidato anterior descartado por geometría o ubicación distinta. Iniciando este sector";
  else if(resumed)status_.message="Mismo sector y planos confirmados. Captura reanudada";
  else status_.message="Mantén el equipo estable en la mano mientras se confirman las superficies";
  if(status_.held_seconds<status_.required_seconds || observations_<5) {
    // Only the currently observed wall(s). A weaker aiming hint and a secondary
    // face that failed to supply a vote in this window contribute no points.
    const bool voted = secondary_face_ && secondary_face_->last_ns == now;
    update_wall_support(observation, *candidate, voted ? secondary : nullptr, ground);
    return;
  }
  const bool keep_secondary_votes=floor && !secondary_confirmed && (secondary_face_ ||
      (upgrade_id && !has_floor(records_.at(upgrade_id-1))));
  if(upgrade_id && status_.observability_rank<=records_.at(upgrade_id-1).observability_rank) {
    const auto& previous=records_.at(upgrade_id-1);
    status_.stage=ReferenceStage::Revisit;status_.held_seconds=status_.required_seconds;
    status_.origin=previous.origin;status_.axes=previous.axes;
    status_.observability_rank=previous.observability_rank;
    status_.message="Se conserva la referencia guardada. Faltan observaciones coincidentes para ampliarla";
    if(!keep_secondary_votes) {
      clear_candidate();
      guide(has_floor(previous),has_two_walls(previous),hint,now);
    }
    return;
  }
  StructuralReferenceRecord record;
  record.id=upgrade_id?upgrade_id:uint32_t(records_.size()+1);record.capture_pose=pose;record.last_seen_timestamp_ns=now;
  record.support_updated_timestamp_ns=now;
  record.origin=array(proposed_origin);record.wall_normal=array(n);record.wall_offset_m=offset;
  record.wall_probability=probability;record.observability_rank=status_.observability_rank;
  record.independent_observations=observations_;
  const V x=V::UnitZ().cross(n).normalized(), y=n.cross(x);
  record.axes={x.x(),x.y(),x.z(),y.x(),y.y(),y.z(),n.x(),n.y(),n.z()};
  // Keep measured samples near these observed planes, bounded by each measured
  // patch extent. No synthetic wall points are generated for recovery.
  std::vector<PatchExtent> measured_patches;
  for(const auto* s:stable_planes)
    if(s!=secondary && retained_plane(*s))measured_patches.emplace_back(*s);
  const SparseVoxelMap support_grid(SparseVoxelMapConfig{.voxel_size_m=.18});
  std::vector<std::unordered_set<VoxelKey,VoxelKeyHash>> support_cells(measured_patches.size());
  for(const auto& point:hold_points_) {
    const V p(point.x_m,point.y_m,point.z_m);
    bool supported=false;
    for (size_t i=0;i<measured_patches.size();++i) {
      if (!measured_patches[i].contains(p)) continue;
      if (const auto key=support_grid.voxel_key_for(point)) support_cells[i].insert(*key);
      supported=true;
    }
    if (supported) record.points.push_back(point);
    if(record.points.size()>=8000-(secondary_confirmed?secondary_face_->points.size():0))break;
  }
  // The planes were fitted on a denser window than the samples we can keep.
  // Confirm that every claimed direction is still represented in the saved set.
  if (support_cells.empty() || std::any_of(support_cells.begin(),support_cells.end(),
      [](const auto& cells){return cells.size()<6;}) ||
      (record.observability_rank==3 && record.points.size()<50)) {
    clear_candidate();
    status_.stage=ReferenceStage::Searching;status_.reference_id=0;status_.held_seconds=0;
    status_.message="Faltaron puntos medidos en alguna de las superficies. Vuelve a encuadrar el sector";
    return;
  }
  for (size_t i=0;i<measured_patches.size();++i) {
    const auto& patch=measured_patches[i];
    record.planes.push_back({array(patch.n), array(patch.center), -patch.n.dot(patch.center),
                             static_cast<uint32_t>(support_cells[i].size()), std::abs(patch.n.z())>.985, observations_});
  }
  if(secondary_confirmed) {
    const auto& face=*secondary_face_;
    std::unordered_set<VoxelKey,VoxelKeyHash> cells;
    for(const auto& point:face.points) {
      if(const auto key=support_grid.voxel_key_for(point)) cells.insert(*key);
      record.points.push_back(point);
    }
    const auto& plane=face.planes[0];
    record.planes.push_back({plane.normal,plane.center,plane.offset_m,
                             static_cast<uint32_t>(cells.size()),false,face.views});
  }
  if(upgrade_id) {
    auto& previous=records_.at(upgrade_id-1);
    // A primary wall may continue into an adjacent room. Upgrading an ID also
    // requires every previously measured patch to be present at its old location.
    const bool same_support=std::all_of(previous.planes.begin(),previous.planes.end(),[&](const auto& old) {
      const V old_center(old.center.data()),old_normal(old.normal.data());
      return std::any_of(record.planes.begin(),record.planes.end(),[&](const auto& current) {
        const V center(current.center.data()),normal_now(current.normal.data());
        return old.floor==current.floor && std::abs(old_normal.dot(normal_now))>.998 &&
               (center-old_center).norm()<=.75 && std::abs(old_normal.dot(center-old_center))<.035 &&
               std::abs(normal_now.dot(old_center-center))<.035;
      });
    });
    if(!same_support) {
      clear_candidate();
      status_.stage=ReferenceStage::Revisit;status_.origin=previous.origin;status_.axes=previous.axes;
      status_.observability_rank=previous.observability_rank;
      status_.message="La ampliación no coincide con las superficies del sector guardado. Vuelve al punto de captura";
      guide(has_floor(previous),has_two_walls(previous),nullptr,now);
      return;
    }
    // A reference's origin is stable for future control measurements.
    record.origin=previous.origin;record.axes=previous.axes;
    record.wall_normal=previous.wall_normal;record.wall_offset_m=previous.wall_offset_m;
    record.capture_pose=previous.capture_pose;
    previous=std::move(record);
  } else records_.push_back(std::move(record));
  const auto& saved=records_.at(upgrade_id?upgrade_id-1:records_.size()-1);
  status_.reference_id=saved.id;
  status_.reference_count=uint32_t(records_.size());status_.origin=saved.origin;status_.axes=saved.axes;
  status_.stage=ReferenceStage::Confirmed;
  status_.held_seconds=status_.required_seconds;
  status_.message=status_.observability_rank<3
      ?std::string("Referencia parcial guardada. ")+partial_geometry(saved)+". Puedes completar la toma desde otra vista"
      :"Referencia guardada; continúa y repite en otra habitación o al cambiar de planta";
  // A partial is already a usable constraint. Its pending third face can still
  // collect the missing view(s) while the operator holds this same sector.
  if(keep_secondary_votes && saved.observability_rank==2)extending_id_=saved.id;
  else {
    clear_candidate();
    guide(floor,secondary_confirmed,hint,now);
  }
}

StructuralReferenceService::StructuralReferenceService(bool enabled, bool correct_revisits,
                                                     std::optional<double> wall_voxel_size)
    :enabled_(enabled), correct_revisits_(enabled && correct_revisits),
     collect_wall_support_(wall_voxel_size.has_value()), tracker_(wall_voxel_size) {
  if(enabled_)worker_=std::thread([this] {
    try { run(); }
    catch (const std::exception& error) { stop_with_error(error.what()); }
    catch (...) { stop_with_error("excepción desconocida al procesar geometría"); }
  });
}
void StructuralReferenceTracker::mark_verified_revisit(uint32_t id, uint64_t time, uint32_t measured_rank) {
  auto& record = records_.at(id - 1);
  record.last_seen_timestamp_ns = time;
  clear_candidate();
  status_.timestamp_ns = std::max(status_.timestamp_ns, time);
  status_.stage = ReferenceStage::Revisit;
  status_.reference_id = id;
  status_.observability_rank = record.observability_rank;
  status_.wall_probability = float(record.wall_probability);
  status_.origin = record.origin;
  status_.axes = record.axes;
  status_.held_seconds = status_.required_seconds;
  status_.message = "Reobservada la referencia " + std::to_string(id);
  if (measured_rank < record.observability_rank)
    status_.message += ". Esta revisita mide " + std::to_string(measured_rank) + "/3 direcciones";
  guide(has_floor(record),has_two_walls(record),nullptr,time);
}
void StructuralReferenceService::stop_with_error(std::string message) {
  std::lock_guard lock(mutex_);
  fatal_message_ = "Fallo fatal del servicio de referencias: " + message;
  stopping_ = true;
  failed_.store(true);
  wake_.notify_all();
}
std::string StructuralReferenceService::fatal_reason() const {
  std::lock_guard lock(mutex_);
  return fatal_message_;
}
StructuralReferenceService::~StructuralReferenceService(){finish();}
void StructuralReferenceService::submit(const std::vector<MapPoint>& points,const PoseEstimate& pose,
                                        bool stationary,bool gravity, ReferenceMotionIssue issue) {
  if(!enabled_)return;
  std::lock_guard lock(mutex_);
  const auto now=pose.timestamp.nanoseconds;
  if(stopping_ || (last_submit_ && now<=last_submit_))return;
  const auto clear_window = [&] {
    ++epoch_; pending_.reset(); accumulating_.reset(); window_pose_.reset(); previous_match_.reset();
    wake_.notify_all();
  };
  if (last_input_pose_ && (pose.timestamp.source != last_input_pose_->timestamp.source ||
                           pose.segment_id != last_input_pose_->segment_id)) {
    clear_window();
    departed_.reset();
    tracker_.invalidate(now);
  } else if (last_submit_ && now-last_submit_ > 250'000'000ULL) {
    clear_window();
    tracker_.pause(now, ReferenceMotionIssue::FrameGap);
  }
  last_input_pose_ = pose;
  last_submit_=now;
  // A lost pose is not evidence that the operator left a saved reference.
  if (!gravity || pose.state != TrackingState::Tracking) {
    clear_window();
    tracker_.pause(now, ReferenceMotionIssue::ImuCoverage);
    return;
  }
  bool possible_return = false;
  if(correct_revisits_) {
    for (const auto& reference : tracker_.records()) {
      if (!has_revisit_geometry(reference) || pose.segment_id != reference.capture_pose.segment_id ||
          pose.timestamp.source != reference.capture_pose.timestamp.source) continue;
      const double distance = (position(pose) - position(reference.capture_pose)).norm();
      if (distance >= 3.) departed_.set(reference.id);
      if (departed_.test(reference.id) && distance <= 2.) possible_return = true;
    }
  }
  // Do not keep displaying a validated hold while a new two-second window is
  // already known to be moving/invalid. Fence off any in-flight older analysis.
  if (!stationary && issue == ReferenceMotionIssue::None) issue = ReferenceMotionIssue::Movement;
  const bool moving_window = accumulating_ && !accumulating_->imu_stationary;
  if (issue == ReferenceMotionIssue::None && window_pose_ && !moving_window)
    issue = reference_pose_motion(*window_pose_, pose);
  const bool revisit_only = issue != ReferenceMotionIssue::None || moving_window;
  if (revisit_only) {
    // Fresh scans have already been deskewed and registered. They can verify an
    // an existing reference on a slow walk, but moving scans never create a new anchor.
    if (issue != ReferenceMotionIssue::None) tracker_.pause(now, issue);
    if (!possible_return || issue == ReferenceMotionIssue::ImuCoverage) {
      clear_window();
      return;
    }
    if (accumulating_ && !moving_window) clear_window();
    if (window_pose_ && ((position(pose) - position(*window_pose_)).norm() > 1.0 ||
                         rotation(pose).angularDistance(rotation(*window_pose_)) > .35)) {
      clear_window();
      diagnostics_.timestamp_ns = now;
      diagnostics_.reason = "Revisita aplazada: reduce el movimiento para mantener solapamiento durante dos segundos";
    }
  }
  if(!accumulating_) {
    accumulating_.emplace();window_pose_=pose;window_begin_=now;window_frames_=0;
    accumulating_->imu_stationary=!revisit_only;accumulating_->gravity_aligned=true;
    accumulating_->points.reserve(32000);
  }
  auto& window=*accumulating_;window.pose=pose;
  // A 100 ms Livox pattern is too sparse for connected surface patches.
  // Accumulate disjoint 2 s windows in the accepted world frame; no point from
  // a previous window can supply another independent confirmation.
  const size_t frame_count=std::min({points.size(),size_t{1500},size_t{32000}-window.points.size()});
  for(size_t i=0;i<frame_count;++i)
    window.points.push_back(points[(i*points.size()/frame_count+window_frames_)%points.size()]);
  ++window_frames_;
  if(now-window_begin_<2'000'000'000ULL)return;
  ReferenceObservation next;next.pose=pose;next.imu_stationary=window.imu_stationary;
  next.gravity_aligned=window.gravity_aligned;
  const size_t count=std::min(window.points.size(),size_t{8000});
  for(size_t i=0;i<count;++i)next.points.push_back(window.points[i*window.points.size()/count]);
  accumulating_.reset();window_pose_.reset();
  pending_=std::move(next);wake_.notify_all();
}
void StructuralReferenceService::invalidate(){
  if(!enabled_)return;
  std::lock_guard lock(mutex_);++epoch_;pending_.reset();accumulating_.reset();window_pose_.reset();tracker_.invalidate();
  previous_match_.reset();
  wake_.notify_all();
}
void StructuralReferenceService::pause(uint64_t timestamp_ns) {
  if (!enabled_) return;
  std::lock_guard lock(mutex_);
  ++epoch_; pending_.reset(); accumulating_.reset(); window_pose_.reset(); previous_match_.reset();
  tracker_.pause(timestamp_ns, ReferenceMotionIssue::FrameGap);
  wake_.notify_all();
}
void StructuralReferenceService::resume_local_tracking(const PoseEstimate& recovered) {
  if (!enabled_) return;
  std::lock_guard lock(mutex_);
  ++epoch_; pending_.reset(); accumulating_.reset(); window_pose_.reset();
  previous_match_.reset(); confirmed_revisit_.reset(); departed_.reset();
  tracker_.resume_local_tracking(recovered);
  last_input_pose_ = recovered;
  last_submit_ = recovered.timestamp.nanoseconds;
  wake_.notify_all();
}
void StructuralReferenceService::finish(){
  {std::lock_guard lock(mutex_);stopping_=true;}
  wake_.notify_all();if(worker_.joinable())worker_.join();
}
void StructuralReferenceService::wait_until_idle() {
  std::unique_lock lock(mutex_);
  wake_.wait(lock, [&] { return stopping_ || (!processing_window_ && !pending_); });
}
StructuralReferenceStatus StructuralReferenceService::status(const LiveMapCorrection* correction)const {
  std::lock_guard lock(mutex_);
  if(!enabled_) {StructuralReferenceStatus disabled;disabled.stage=ReferenceStage::Suspended;
    disabled.message="Guía de referencias desactivada";return disabled;}
  auto status = tracker_.status();
  if (failed_.load()) {status.stage = ReferenceStage::Suspended; status.message = fatal_message_;}
  else if (diagnostics_.timestamp_ns && status.timestamp_ns >= diagnostics_.timestamp_ns &&
           status.timestamp_ns - diagnostics_.timestamp_ns <= 3'000'000'000ULL &&
           !diagnostics_.reason.empty()) status.message += ". " + diagnostics_.reason;
  else if (correct_revisits_ && status.observability_rank < 3 &&
           (status.stage == ReferenceStage::Revisit || status.stage == ReferenceStage::Confirmed))
    status.message += ". Una revisita parcial verificada permite corregir en las direcciones medidas";
  if (!correction || correction->empty()) return status;
  uint64_t time = status.timestamp_ns;
  if ((status.stage == ReferenceStage::Confirmed || status.stage == ReferenceStage::Revisit) &&
      status.reference_id && status.reference_id <= tracker_.records().size())
    time = tracker_.records()[status.reference_id - 1].capture_pose.timestamp.nanoseconds;
  return correction->apply(status, time);
}
std::shared_ptr<const ReferenceWallSupport> StructuralReferenceService::wall_support(
    const StructuralReferenceStatus& expected) const {
  std::lock_guard lock(mutex_);
  if (!enabled_ || failed_) return {};
  return tracker_.wall_support(expected);
}

std::optional<ConfirmedRevisit> StructuralReferenceService::take_revisit() {
  std::lock_guard lock(mutex_);
  return std::exchange(confirmed_revisit_, std::nullopt);
}
RevisitDiagnostics StructuralReferenceService::diagnostics() const {
  std::lock_guard lock(mutex_);
  auto result = diagnostics_;
  if (!correct_revisits_ || !result.reason.empty()) return result;
  if (tracker_.records().empty())
    result.reason = "Todavía no se ha guardado una referencia estructural";
  else if (std::none_of(tracker_.records().begin(), tracker_.records().end(),has_revisit_geometry))
    result.reason = "Faltan planos medidos que respalden las referencias guardadas";
  else if (departed_.none())
    result.reason = "Esperando una salida de al menos 3 m de una referencia en este segmento";
  else
    result.reason = "Esperando observaciones suficientes al volver a menos de 2 m de la referencia";
  return result;
}
void StructuralReferenceService::report_revisit(uint64_t timestamp_ns, std::string reason) {
  std::lock_guard lock(mutex_);
  if (timestamp_ns >= diagnostics_.timestamp_ns) {
    diagnostics_.timestamp_ns = timestamp_ns;
    diagnostics_.reason = std::move(reason);
  }
}
void StructuralReferenceService::verify_window(std::optional<StructuralRevisitMatch> match,
                                                const PoseEstimate& observed) {
  if (!match || !departed_.test(match->reference_id) ||
      (position(observed) - position(tracker_.records()[match->reference_id - 1].capture_pose)).norm() > 2.) {
    previous_match_.reset();
    if (match) diagnostics_.reason = "Revisita sin corregir: falta salir y volver a la referencia identificada";
    return;
  }
  const auto& record=tracker_.records()[match->reference_id-1];
  const auto support_time=record.support_updated_timestamp_ns ? record.support_updated_timestamp_ns :
                                                              record.capture_pose.timestamp.nanoseconds;
  const bool partial_view_of_corner = record.observability_rank == 3 && record.planes.size() == 3 &&
                                       match->observability_rank == 2;
  if (support_time != match->anchor_timestamp_ns ||
      (record.observability_rank != match->observability_rank && !partial_view_of_corner)) {
    previous_match_.reset();
    diagnostics_.reason = "La referencia cambió de soporte. Esperando otra observación";
    return;
  }
  const auto& previous = previous_match_;
  if (previous && previous->match.reference_id == match->reference_id &&
      previous->match.anchor_timestamp_ns == match->anchor_timestamp_ns &&
      previous->match.observability_rank == match->observability_rank &&
      Eigen::Map<const Eigen::Matrix3d>(previous->match.translation_projector.data()).isApprox(
          Eigen::Map<const Eigen::Matrix3d>(match->translation_projector.data()), 1e-7) &&
      observed.timestamp.nanoseconds > previous->observed_pose.timestamp.nanoseconds &&
      observed.timestamp.nanoseconds - previous->observed_pose.timestamp.nanoseconds <= 3'000'000'000ULL) {
    const auto prev_rotation = rotation(previous->match.corrected_pose) * rotation(previous->observed_pose).conjugate();
    const V predicted = position(previous->match.corrected_pose) +
                           prev_rotation * (position(observed) - position(previous->observed_pose));
    const auto current_rotation = rotation(match->corrected_pose) * rotation(observed).conjugate();
    V difference=predicted-position(match->corrected_pose);
    double angle=prev_rotation.angularDistance(current_rotation);
    if (match->observability_rank<3)
      difference=Eigen::Map<const Eigen::Matrix3d>(match->translation_projector.data())*difference;
    if (match->observability_rank==1) {
      const V normal(match->plane_normal.data());
      angle=std::acos(std::clamp((prev_rotation.conjugate()*normal).dot(current_rotation.conjugate()*normal),-1.,1.));
    }
    if (difference.norm() <= .035 && angle <= .015) {
      confirmed_revisit_ = ConfirmedRevisit{*match, observed};
      tracker_.mark_verified_revisit(match->reference_id, observed.timestamp.nanoseconds, match->observability_rank);
      diagnostics_.reason = match->observability_rank<3
          ?"Revisita parcial confirmada en dos observaciones independientes"
          :"Revisita confirmada en dos observaciones independientes";
      departed_.reset(match->reference_id);
      previous_match_.reset();
      return;
    }
  }
  diagnostics_.reason = previous_match_ ? "Los ajustes de la revisita discrepan; esperando otra observación" :
                                          "Primera coincidencia; esperando otra observación independiente";
  previous_match_ = ConfirmedRevisit{*match, observed};
}
std::vector<StructuralReferenceRecord> StructuralReferenceService::records()const {
  std::lock_guard lock(mutex_);return tracker_.records();
}
void StructuralReferenceService::run() {
  std::unique_lock lock(mutex_);
  while(true) {
    wake_.wait(lock,[this]{return stopping_||pending_.has_value();});
    if(!pending_) {if(stopping_)break;continue;}
    auto observation=std::move(*pending_);pending_.reset();const auto epoch=epoch_;
    processing_window_ = true;
    std::vector<StructuralReferenceRecord> candidates;
    const auto& pose = observation.pose;
    if (observation.gravity_aligned && departed_.any()) {
      const auto& records = tracker_.records();
      const bool returned = std::any_of(records.begin(), records.end(), [&](const auto& r) {
        return departed_.test(r.id) && r.capture_pose.segment_id == pose.segment_id &&
               (position(pose) - position(r.capture_pose)).norm() <= 2.;
      });
      // Include neighbors even when unarmed so a second plausible reference vetoes a closure.
      if (returned) {
        for (const auto& r : records)
          if (has_revisit_geometry(r) && (position(pose) - position(r.capture_pose)).norm() <= 5.)
            candidates.push_back(r);
      }
    }
    lock.unlock();
    std::vector<sensors::LidarPoint> points;points.reserve(observation.points.size());
    for(const auto& p:observation.points)points.push_back({.x_m=float(p.x_m),.y_m=float(p.y_m),.z_m=float(p.z_m)});
    geometry::LiveGeometryConfig config;config.maximum_input_points=8000;config.maximum_surfaces=12;
    config.collect_support_indices = collect_wall_support_;
    config.maximum_plane_hypotheses=16;config.ransac_iterations=64;config.surface_cell_size_m=.20;
    geometry::GeometrySnapshot scene;
    if (observation.imu_stationary)
      scene=geometry::extract_geometry(points,observation.pose.timestamp.nanoseconds,config);
    std::string reason;
    const auto match = candidates.empty() ? std::nullopt :
        match_structural_revisit(candidates, observation.points, pose, &reason);
    lock.lock();
    if(epoch==epoch_) {
      if (observation.imu_stationary) tracker_.consume(observation,scene);
      if (correct_revisits_) {
        if (!candidates.empty()) {
          ++diagnostics_.attempts;
          diagnostics_.timestamp_ns = pose.timestamp.nanoseconds;
          diagnostics_.reason = std::move(reason);
        }
        verify_window(match, pose);
      }
    }
    processing_window_ = false;
    wake_.notify_all();
    if(stopping_&&!pending_)break;
  }
}
void StructuralReferenceService::save(const std::filesystem::path& path, const LiveMapCorrection* correction)const {
  if(std::filesystem::exists(path))throw std::runtime_error("Reference destination exists: " + path.string());
  auto values=records();
  if (correction && !correction->empty())
    for (auto& record : values) record = correction->apply(record);
  std::ofstream out(path);if(!out)throw std::runtime_error("Cannot open reference output: " + path.string());
  out<<std::setprecision(12)<<"{\"schema\":\"atlas_structural_references_v1\",\"local_only\":true,\"neural_model\":\"structural_patch_v1\",\"neural_model_provisional\":true,\"frames\":[";
  for(size_t i=0;i<values.size();++i) {
    const auto& r=values[i];if(i)out<<',';
    out<<"{\"id\":\"ref_"<<r.id<<"\",\"origin_m\":["<<r.origin[0]<<','<<r.origin[1]<<','<<r.origin[2]<<"],\"axes_columns\":[";
    for(size_t j=0;j<3;++j){if(j)out<<',';out<<'['<<r.axes[j*3]<<','<<r.axes[j*3+1]<<','<<r.axes[j*3+2]<<']';}
    out<<"],\"measured_planes\":[";
    for (size_t j=0;j<r.planes.size();++j) {
      const auto& plane=r.planes[j];
      if (j) out<<',';
      out<<"{\"kind\":\""<<(plane.floor?"floor_candidate":"vertical")<<"\",\"normal\":["
         <<plane.normal[0]<<','<<plane.normal[1]<<','<<plane.normal[2]<<"],\"center_m\":["
         <<plane.center[0]<<','<<plane.center[1]<<','<<plane.center[2]<<"],\"offset_m\":"<<plane.offset_m
         <<",\"support_cells\":"<<plane.support_cells
         <<",\"independent_observations\":"<<plane.independent_observations<<'}';
    }
    out<<"],\"wall_normal\":["<<r.wall_normal[0]<<','<<r.wall_normal[1]<<','<<r.wall_normal[2]<<"],\"wall_offset_m\":"<<r.wall_offset_m
       <<",\"observability_rank\":"<<r.observability_rank<<",\"confirmed_timestamp_ns\":"<<r.capture_pose.timestamp.nanoseconds
       <<",\"last_seen_timestamp_ns\":"<<r.last_seen_timestamp_ns<<",\"independent_observations\":"<<r.independent_observations
       <<",\"support_updated_timestamp_ns\":"<<r.support_updated_timestamp_ns
       <<",\"wall_probability\":"<<r.wall_probability<<",\"support_points\":"<<r.points.size()<<",\"local_only\":true}";
  }
  out<<"],\"accuracy_verified\":false,\"origin_is_virtual_until_physically_identified\":true}\n";
  out.close();
  if(!out)throw std::runtime_error("Could not finish writing references: " + path.string());
}
} // namespace atlas::slam

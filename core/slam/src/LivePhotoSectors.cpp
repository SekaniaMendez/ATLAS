#include "LivePhotoSectors.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <bit>
#include <condition_variable>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <thread>

namespace atlas::slam {
namespace fs = std::filesystem;
namespace {
using Vector = Eigen::Vector3d;
struct Vertex {
  Vector p;
  uint32_t pixel;
  double depth;
};
struct View {
  PoseEstimate pose;
  std::shared_ptr<const sensors::CameraRgbFrame> photo;
  std::vector<Vertex> vertices;
};
using Triangle = std::array<int,3>;
using Cell = std::array<int64_t,3>;

std::ofstream output(const fs::path& path) {
  std::ofstream file;
  file.exceptions(std::ios::failbit | std::ios::badbit);
  file.open(path, std::ios::binary);
  return file;
}

// 24-bit TGA, top-left origin. OBJ material paths stay relative when transferring a sector.
void write_texture(const fs::path& path, const sensors::CameraRgbFrame& image) {
  std::array<unsigned char,18> header{};
  header[2]=2; header[12]=image.width&255; header[13]=image.width>>8;
  header[14]=image.height&255; header[15]=image.height>>8; header[16]=24; header[17]=0x20;
  auto bgr=image.rgb;
  for (size_t i=0;i<bgr.size();i+=3) std::swap(bgr[i],bgr[i+2]);
  auto file=output(path);
  file.write(reinterpret_cast<const char*>(header.data()),header.size());
  file.write(reinterpret_cast<const char*>(bgr.data()),bgr.size());
  file.close();
}

std::vector<Triangle> triangulate(const View& view, const std::set<Cell>& covered,
                                  std::set<Cell>& added) {
  const auto width=view.photo->width, height=view.photo->height;
  const unsigned step=std::max(2u,width/28);
  const unsigned cols=(width+step-1)/step, rows=(height+step-1)/step;
  std::vector<int> grid(cols*rows,-1);
  for (size_t i=0;i<view.vertices.size();++i) {
    const auto& v=view.vertices[i];
    auto& slot=grid[(v.pixel/width/step)*cols+(v.pixel%width/step)];
    if (slot<0 || v.depth<view.vertices[slot].depth) slot=static_cast<int>(i);
  }
  std::vector<Triangle> triangles;
  auto add=[&](int a,int b,int c) {
    if (a<0 || b<0 || c<0) return;
    const auto& x=view.vertices[a]; const auto& y=view.vertices[b]; const auto& z=view.vertices[c];
    const double near=std::min({x.depth,y.depth,z.depth});
    const double limit=std::min(.55,.06+.19*near);
    if (std::max({x.depth,y.depth,z.depth})-near > std::min(.28,.035+.12*near) ||
        std::max({(x.p-y.p).norm(),(x.p-z.p).norm(),(y.p-z.p).norm()})>limit ||
        (y.p-x.p).cross(z.p-x.p).squaredNorm()<1e-12) return;
    const Vector center=(x.p+y.p+z.p)/3.;
    Cell cell{};
    for (size_t j=0;j<3;++j) cell[j]=static_cast<int64_t>(std::floor(center[j]/.035));
    if (covered.contains(cell)) return;
    added.insert(cell);
    triangles.push_back({a,b,c});
  };
  for (unsigned y=1;y<rows;++y) for (unsigned x=1;x<cols;++x) {
    const auto i=y*cols+x;
    const int a=grid[i-cols-1],b=grid[i-cols],c=grid[i-1],d=grid[i];
    if (a<0 || d<0) {add(a,c,b); add(b,c,d);}
    else {add(a,c,d); add(a,d,b);}
  }
  return triangles;
}

Vector position(const PoseEstimate& p) { return {p.x_m,p.y_m,p.z_m}; }
bool distinct(const PoseEstimate& a,const PoseEstimate& b) {
  const Eigen::Quaterniond qa(a.qw,a.qx,a.qy,a.qz),qb(b.qw,b.qx,b.qy,b.qz);
  return (position(a)-position(b)).norm()>=.20 || qa.angularDistance(qb)>=.20;
}
}

struct LivePhotoSectors::Impl {
  Impl(fs::path path, Mode mode, bool save_returns): root(std::move(path)), mode(mode), save_returns(save_returns) {
    if (!fs::create_directory(root)) throw std::runtime_error("Photo-sector directory already exists");
    if (mode==Mode::Live) worker=std::thread([this]{run();});
  }
  fs::path root,folder;
  Mode mode;
  bool save_returns;
  std::mutex mutex;
  std::condition_variable changed;
  std::optional<View> pending;
  bool stopped=false;
  std::thread worker;
  uint64_t last_offer=0;
  std::vector<PoseEstimate> poses;
  std::set<Cell> coverage;
  std::string obj,materials;
  size_t sector=0,vertex_count=0;

  void save(const View& v) {
    const bool next=poses.empty() || poses.front().segment_id!=v.pose.segment_id ||
        (position(poses.front())-position(v.pose)).norm()>2.0 || poses.size()>=8;
    if (!next && std::any_of(poses.begin(),poses.end(),[&](const auto& p){return !distinct(p,v.pose);})) return;
    std::set<Cell> added;
    const auto faces=triangulate(v,next?empty_coverage:coverage,added);
    if (faces.size()<10) return;
    if (next) {
      folder=root/("sector-"+std::to_string(++sector));
      fs::create_directory(folder);
      poses.clear();coverage.clear();materials.clear();vertex_count=0;
      obj="# ATLAS provisional local SLAM metres, Z up\nmtllib sector.mtl\n";
    }
    const auto id=std::to_string(v.photo->timestamp_ns);
    write_texture(folder/(id+".tga"),*v.photo);
    // Each record is a projected return in texture pixels and local SLAM metres.
    // Keep observations even where triangulation omitted cells covered by an earlier view.
    if (save_returns) {
      const auto samples_path=folder/(id+".pts");
      const auto temporary=folder/(id+".pts.tmp");
      auto samples=output(temporary);
      static_assert(std::endian::native==std::endian::little && sizeof(float)==4);
      for (const auto& vertex:v.vertices) {
        const std::array<float,5> record{static_cast<float>(vertex.pixel%v.photo->width),
          static_cast<float>(vertex.pixel/v.photo->width),static_cast<float>(vertex.p.x()),
          static_cast<float>(vertex.p.y()),static_cast<float>(vertex.p.z())};
        samples.write(reinterpret_cast<const char*>(record.data()),sizeof(record));
      }
      samples.close();fs::rename(temporary,samples_path);
    }
    materials+="newmtl foto"+id+"\nKd 1 1 1\nmap_Kd "+id+".tga\n";
    std::ostringstream patch;
    Vector optical_center=position(v.pose);
    if (v.photo->lens_matches_calibration) {
      using RotationMatrix=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
      const Eigen::Map<const RotationMatrix> r(v.photo->camera_from_lidar_rotation.data());
      const Eigen::Map<const Vector> t(v.photo->camera_from_lidar_translation.data());
      const Eigen::Quaterniond q(v.pose.qw,v.pose.qx,v.pose.qy,v.pose.qz);
      optical_center+=q*(-r.transpose()*t);
    }
    patch<<std::setprecision(10)<<"# atlas_view "<<id<<' '<<v.pose.segment_id<<' '
         <<optical_center.x()<<' '<<optical_center.y()<<' '<<optical_center.z()<<"\n"
         <<"g foto"<<id<<"\nusemtl foto"<<id<<"\n";
    std::vector<size_t> indices(v.vertices.size());
    for (const auto& f:faces) for (auto j:f) if (!indices[j]) {
      const auto& p=v.vertices[j];
      indices[j]=++vertex_count;
      patch<<"v "<<p.p.x()<<' '<<p.p.y()<<' '<<p.p.z()<<"\nvt "
           <<((p.pixel%v.photo->width)+.5)/v.photo->width<<' '
           <<1.-((p.pixel/v.photo->width)+.5)/v.photo->height<<'\n';
    }
    for (const auto& f:faces) {
      patch<<"f"; for (auto j:f) patch<<' '<<indices[j]<<'/'<<indices[j]; patch<<'\n';
    }
    obj+=patch.str();
    for (const auto& [name,data]:std::array<std::pair<const char*,const std::string*>,2>{{
        {"sector.mtl",&materials},{"sector.obj",&obj}}}) {
      const fs::path temp=folder/(std::string(name)+".tmp");
      auto file=output(temp); file<<*data; file.close(); fs::rename(temp,folder/name);
    }
    coverage.insert(added.begin(),added.end()); poses.push_back(v.pose);
    auto status=output(root/"status.tmp");
    status<<"{\"sector\":"<<sector<<",\"views\":"<<poses.size()<<"}\n";
    status.close();fs::rename(root/"status.tmp",root/"status.json");
    std::cout<<"[ATLAS PHOTO] "<<(folder/"sector.obj")<<" vistas="<<poses.size()
             <<" triangulos_nuevos="<<faces.size()<<std::endl;
  }
  const std::set<Cell> empty_coverage{};
  void run() {
    try {
      for (;;) {
        std::unique_lock lock(mutex);
        changed.wait(lock,[&]{return pending || stopped;});
        if (!pending) return;
        auto view=std::move(*pending);pending.reset();lock.unlock();
        save(view);
      }
    } catch (const std::exception& e) {
      std::lock_guard lock(mutex);stopped=true;
      std::cerr<<"[ATLAS PHOTO] Exportación de sectores detenida: "<<e.what()<<std::endl;
    }
  }
};

LivePhotoSectors::LivePhotoSectors(const fs::path& root, Mode mode, bool save_returns):impl_(std::make_unique<Impl>(root,mode,save_returns)) {}
LivePhotoSectors::~LivePhotoSectors() {finish();}
void LivePhotoSectors::finish() {
  {std::lock_guard lock(impl_->mutex);impl_->stopped=true;}
  impl_->changed.notify_one();
  if (impl_->worker.joinable()) impl_->worker.join();
}
void LivePhotoSectors::offer(const PoseEstimate& pose,std::shared_ptr<const sensors::CameraRgbFrame> image,
                             std::span<const MapPoint> world,std::span<const ProjectedCameraColor> pixels) {
  if (!image || pixels.size()<12 || pose.state!=TrackingState::Tracking) return;
  std::unique_lock lock(impl_->mutex,std::try_to_lock);
  if (!lock || impl_->stopped || impl_->pending) return;
  const auto stamp=pose.timestamp.nanoseconds;
  if (stamp<=impl_->last_offer || stamp-impl_->last_offer<500'000'000) return;
  View view{pose,std::move(image),{}};
  view.vertices.reserve(pixels.size());
  for (const auto& pixel:pixels) {
    if (pixel.point_index>=world.size() || pixel.depth_m<=0 || pixel.depth_m>8) continue;
    const auto& point=world[pixel.point_index];
    view.vertices.push_back({{point.x_m,point.y_m,point.z_m},pixel.pixel,pixel.depth_m});
  }
  impl_->last_offer=stamp;
  if (impl_->mode==Mode::Replay) {
    lock.unlock();
    impl_->save(view);
    return;
  }
  impl_->pending=std::move(view);
  lock.unlock();
  impl_->changed.notify_one();
}
}

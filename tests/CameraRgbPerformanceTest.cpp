#include "StorageTestSupport.hpp"
#include "CameraPreviewArchive.hpp"
#include <algorithm>
#include <iostream>
#include <sqlite3.h>
using namespace atlas::slam;
namespace {
MapPoint point_for(size_t index) {
  const size_t block=index/35, local=index%35;
  return {.x_m=(double((block%128)*8+local%7)+.5)*.05,
          .y_m=(double((block/128)*8+local/7)+.5)*.05,.z_m=.025};
}
double milliseconds(auto begin,auto end) {return std::chrono::duration<double,std::milli>(end-begin).count();}
void scenario(size_t map_count) {
  TempDirectory directory;
  SparseVoxelMap map({.voxel_size_m=.05,.max_samples_per_voxel=1});
  for(size_t i=0;i<map_count;++i) map.insert(point_for(i));
  constexpr size_t rgb_count=20'000,scans=120;
  std::vector<MapPoint> points;std::vector<ProjectedCameraColor> colors;
  for(size_t i=0;i<rgb_count;++i) {
    points.push_back(point_for(i*(map_count/rgb_count)));
    colors.push_back({i,{uint8_t(i),uint8_t(i>>8),10},100,200});
  }
  CameraPreviewCache cache;
  CameraRgbArchive archive(directory.path/"colors.sqlite");
  cache.update(map,points,colors);archive.update(map,points,colors);
  sqlite3* observer=nullptr;
  REQUIRE(sqlite3_open_v2((directory.path/"colors.sqlite").string().c_str(),&observer,SQLITE_OPEN_READONLY,nullptr)==SQLITE_OK);
  const auto data_version=[&] {
    sqlite3_stmt* statement=nullptr;
    REQUIRE(sqlite3_prepare_v2(observer,"PRAGMA data_version",-1,&statement,nullptr)==SQLITE_OK);
    REQUIRE(sqlite3_step(statement)==SQLITE_ROW);
    const auto version=sqlite3_column_int64(statement,0);sqlite3_finalize(statement);return version;
  };
  const auto initial_version=data_version();
  std::vector<double> cache_ms,archive_ms,repeat_ms;
  for(size_t scan=0;scan<scans;++scan) {
    // A growing map, with 1000 spatially distributed revisited cells. Keep
    // RGB representatives unchanged here so this measures avoidable work.
    for(size_t i=0;i<1000;++i) map.insert(point_for((scan*17+i*131)%map_count));
    for(size_t i=0;i<64;++i) map.insert(point_for(map_count+scan*64+i));
    const auto start=std::chrono::steady_clock::now();
    cache.prune(map);
    const auto after_cache=std::chrono::steady_clock::now();
    archive.prune(map);
    const auto after_archive=std::chrono::steady_clock::now();
    // Repeated projection of the same already-recorded exposure, as occurs
    // in recent RGB backlog retry. This must not need fresh durable writes.
    for(size_t i=0;i<5;++i) archive.update(map,std::span(points).first(100),std::span(colors).first(100));
    const auto after_repeat=std::chrono::steady_clock::now();
    cache_ms.push_back(milliseconds(start,after_cache));archive_ms.push_back(milliseconds(after_cache,after_archive));
    repeat_ms.push_back(milliseconds(after_archive,after_repeat));
    REQUIRE(cache.size()==rgb_count && archive.size()==rgb_count);
  }
  auto stats=[](std::vector<double> values) {double sum=0;for(double value:values)sum+=value;std::sort(values.begin(),values.end());return std::pair(sum/values.size(),values[size_t(values.size()*.95)]);};
  const auto c=stats(cache_ms),a=stats(archive_ms),r=stats(repeat_ms);
  std::cout<<"map="<<map_count<<" rgb="<<rgb_count<<" scans="<<scans
           <<" cache_mean_ms="<<c.first<<" cache_p95_ms="<<c.second
           <<" archive_mean_ms="<<a.first<<" archive_p95_ms="<<a.second
           <<" five_repeats_mean_ms="<<r.first<<" five_repeats_p95_ms="<<r.second<<'\n';
  REQUIRE(map.voxel_count()==map_count+scans*64);
  REQUIRE(data_version()==initial_version); // Repeated identical RGB causes zero durable DB mutations.
  colors[0].rgb[0]^=1;
  archive.update(map,std::span(points).first(1),std::span(colors).first(1));
  REQUIRE(data_version()!=initial_version); // The observer detects real new color normally.
  sqlite3_close(observer);
}
}
int main(){try{scenario(150'000);scenario(500'000);}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}

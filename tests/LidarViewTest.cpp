#include <atlas/preprocessing/SensorPreprocessor.hpp>
#include <atlas/sensors/LidarViewMask.hpp>
#include "../apps/common/LidarViewOptions.hpp"
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
namespace {
void check(bool value,const char* message){if(!value)throw std::runtime_error(message);}
struct Sink:atlas::sensors::ISensorDataSink{
  atlas::sensors::LidarFrame frame;
  void on_lidar_frame(const atlas::sensors::LidarFrame& f)override{frame=f;}
};
}
int main(){
  atlas::apps::LidarViewOptions live(true),replay;
  check(live.mask.enabled && !replay.mask.enabled,"live/replay mask defaults changed");
  check(live.map_only && !live.tracking_mask().enabled && live.output_mask().enabled,
        "default front map should retain 360-degree tracking");
  auto mask=live.mask;mask.validate();
  check(mask.keeps(-2,0,0) && !mask.keeps(2,0,0),"cable side must be -X");
  check(mask.keeps(0,2,1) && mask.keeps(0,-2,-1) && mask.keeps(0,0,2),"boundary/vertical ray lost");
  check(!mask.keeps(std::numeric_limits<double>::quiet_NaN(),0,0),"nonfinite point accepted");
  mask.forward_yaw_degrees=0;check(mask.keeps(2,0,0) && !mask.keeps(-2,0,0),"logo side incorrect");
  mask.horizontal_fov_degrees=0;bool bad=false;try{mask.validate();}catch(const std::invalid_argument&){bad=true;}
  check(bad,"zero FOV allowed");
  atlas::sensors::SensorDataBus bus;auto sink=std::make_shared<Sink>();const auto subscription=bus.subscribe(sink);
  atlas::preprocessing::SensorPreprocessorConfig config;config.view_mask=live.mask;config.minimum_lidar_distance_m=.85F;
  atlas::preprocessing::SensorPreprocessor filter(bus,config);
  atlas::sensors::LidarFrame input;input.timestamp.nanoseconds=123;input.points={
    {.x_m=-2,.y_m=.1F,.z_m=.2F,.reflectivity=120,.tag=0},
    {.x_m=2,.y_m=.1F,.z_m=.2F,.reflectivity=120,.tag=0},
    {.x_m=-.4F,.y_m=0,.z_m=0,.reflectivity=120,.tag=0}};
  filter.on_lidar_frame(input);
  check(sink->frame.points.size()==1 && sink->frame.points[0].x_m==-2,"preprocessor did not combine range and direction");
  check(input.points.size()==3 && sink->frame.timestamp.nanoseconds==123,"mask mutated RAW/time");
  (void)subscription;
}

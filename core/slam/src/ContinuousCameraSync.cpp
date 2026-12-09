#include "ContinuousCameraSync.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace atlas::slam {
namespace {
constexpr uint64_t second = 1'000'000'000;
double seconds_from(uint64_t time, uint64_t anchor) {
  return time >= anchor ? double(time-anchor)*1e-9 : -double(anchor-time)*1e-9;
}
bool known(timesync::ClockSource c) {
  return c==timesync::ClockSource::Unsynchronized || c==timesync::ClockSource::Ptp || c==timesync::ClockSource::Gps;
}
struct Signal { std::vector<double> time, value; std::vector<bool> valid; };
struct Grid { double start=0; std::vector<double> value; std::vector<bool> valid; };
Grid resample(const Signal& s, double start, double end, double maximum_gap) {
  Grid out; out.start=start;
  if (s.time.size()<2 || end<=start) return out;
  const size_t count=size_t(std::floor((end-start)/.01))+1;
  out.value.resize(count); out.valid.resize(count);
  size_t right=1;
  for (size_t i=0;i<count;++i) {
    const double t=start+double(i)*.01;
    while (right+1<s.time.size() && s.time[right]<t) ++right;
    const double gap=s.time[right]-s.time[right-1];
    if (t<s.time[right-1] || t>s.time[right] || gap<=0 || gap>maximum_gap ||
        !s.valid[right-1] || !s.valid[right]) continue;
    const double a=(t-s.time[right-1])/gap;
    out.value[i]=s.value[right-1]*(1-a)+s.value[right]*a; out.valid[i]=true;
  }
  return out;
}
bool excited(std::vector<double> values) {
  if (values.size()<100) return false;
  const double mean=std::accumulate(values.begin(),values.end(),0.0)/values.size();
  double variance=0; for (double v:values) variance+=(v-mean)*(v-mean);
  std::sort(values.begin(),values.end());
  return std::sqrt(variance/values.size())>=.08 &&
      values[size_t(.9*(values.size()-1))]-values[size_t(.1*(values.size()-1))]>=.25;
}
double correlation(const Grid& phone, const Grid& gyro, size_t begin, size_t end, double shift) {
  size_t available=0,count=0;
  double sx=0,sy=0,sxx=0,syy=0,sxy=0;
  for(size_t i=begin;i<end;++i) {
    if(!phone.valid[i]) continue;
    ++available;
    const double index=(phone.start+double(i)*.01+shift-gyro.start)*100;
    if(index<0 || index>=double(gyro.value.size()-1)) continue;
    const size_t j=size_t(index);
    if(!gyro.valid[j] || !gyro.valid[j+1]) continue;
    const double a=index-double(j), x=phone.value[i], y=gyro.value[j]*(1-a)+gyro.value[j+1]*a;
    ++count; sx+=x;sy+=y;sxx+=x*x;syy+=y*y;sxy+=x*y;
  }
  if(count<300 || count<double(available)*.8) return -2;
  const double vx=sxx-sx*sx/count,vy=syy-sy*sy/count;
  if(vx<=1e-12 || vy<=1e-12) return -2;
  return (sxy-sx*sy/count)/std::sqrt(vx*vy);
}
double median(std::vector<double> values) {
  if(values.empty()) return 0;
  std::sort(values.begin(),values.end());
  const size_t n=values.size();
  return n%2 ? values[n/2] : .5*(values[n/2-1]+values[n/2]);
}
}

ContinuousCameraSync::ContinuousCameraSync(timesync::ClockSource clock, Now now)
    :clock_(clock),now_(std::move(now)) {
  if(!known(clock_) || !now_) throw std::invalid_argument("Continuous camera sync requires a known LiDAR clock");
  worker_=std::thread([this]{run();});
}
ContinuousCameraSync::~ContinuousCameraSync() {
  { std::lock_guard lock(mutex_); stopping_=true; }
  wake_.notify_all(); worker_.join();
}
void ContinuousCameraSync::reset_locked(const std::string& reason) {
  phone_.clear();gyro_.clear();drift_history_.clear();model_.reset();
  last_image_.reset();previous_camera_gyro_.reset();phone_anchor_=lidar_anchor_=last_request_phone_=0;
  failed_fits_=0;pending_=false;++epoch_;state_="reacquiring";reason_=reason;
}
void ContinuousCameraSync::request_locked() {
  if(phone_.empty() || gyro_.empty()) return;
  if(!phone_anchor_) { phone_anchor_=phone_.back().timestamp_ns;lidar_anchor_=gyro_.back().timestamp_ns; }
  if(last_request_phone_ && phone_.back().timestamp_ns-last_request_phone_<2*second) return;
  if(phone_.back().timestamp_ns-phone_.front().timestamp_ns<12*second ||
      gyro_.back().timestamp_ns-gyro_.front().timestamp_ns<12*second) return;
  last_request_phone_=phone_.back().timestamp_ns;pending_=true;wake_.notify_one();
}
void ContinuousCameraSync::camera(uint64_t timestamp, std::span<const sensors::CameraMotionSample> samples) {
  if(!timestamp) return;
  std::lock_guard lock(mutex_);
  if(last_image_ && timestamp<*last_image_) reset_locked("phone_clock_regression");
  if(last_image_ && timestamp==*last_image_) return;
  if(model_ && !gyro_.empty()) {
    const auto& m=*model_;
    const long double mapped=static_cast<long double>(timestamp)+m.fit.offset_ns+
        m.drift_ppm*seconds_from(timestamp,m.fit.reference_phone_ns)*1e3;
    // Delayed camera packets are legitimate and can be colored retrospectively.
    // A frame predicted far ahead of available LiDAR data instead pauses new
    // associations until motion resolves clock jump versus delayed IMU input.
    if(mapped>static_cast<long double>(gyro_.back().timestamp_ns)+250'000'000) {
      state_="reacquiring";reason_="camera_time_ahead_of_lidar";failed_fits_=2;
    }
  }
  last_image_=timestamp;camera_received_=now_();
  if(!gyro_.empty()) previous_camera_gyro_=gyro_.back().timestamp_ns;
  for(const auto& s:samples) {
    if(!s.timestamp_ns || s.timestamp_ns>timestamp || (!phone_.empty() && s.timestamp_ns<=phone_.back().timestamp_ns)) continue;
    double norm=0;for(double q:s.rotation_xyzw) norm+=q*q;
    if(!std::isfinite(norm) || std::abs(norm-1)>1e-4) continue;
    phone_.push_back(s);
  }
  while(!phone_.empty() && (phone_.size()>3000 || timestamp-phone_.front().timestamp_ns>45*second)) phone_.pop_front();
  request_locked();
}
void ContinuousCameraSync::gyro(const imu::ImuSample& s) {
  const double speed=std::hypot(double(s.gyro_x_rad_s),double(s.gyro_y_rad_s),double(s.gyro_z_rad_s));
  if(!s.timestamp.nanoseconds || !std::isfinite(speed)) return;
  std::lock_guard lock(mutex_);
  if(s.timestamp.source!=clock_) { reset_locked("lidar_clock_changed");return; }
  if(!gyro_.empty()) {
    const auto previous=gyro_.back().timestamp_ns;
    if(s.timestamp.nanoseconds==previous) return;
    if(s.timestamp.nanoseconds<previous || s.timestamp.nanoseconds-previous>second/4)
      reset_locked("lidar_clock_discontinuity");
  }
  gyro_.push_back({s.timestamp.nanoseconds,speed});gyro_received_=now_();
  while(gyro_.size()>18000 || gyro_.back().timestamp_ns-gyro_.front().timestamp_ns>60*second) gyro_.pop_front();
  request_locked();
}
void ContinuousCameraSync::wait_until_idle() {
  std::unique_lock lock(mutex_);idle_.wait(lock,[this]{return !pending_&&!busy_;});
}

ContinuousCameraSync::Fit ContinuousCameraSync::fit(const std::vector<sensors::CameraMotionSample>& phone,
    const std::vector<Gyro>& gyro, uint64_t pa, uint64_t la,
    const std::optional<Model>& previous, bool wide) {
  Fit result;
  if(phone.size()<100 || gyro.size()<300 || !pa || !la) return result;
  const uint64_t end=phone.back().timestamp_ns;
  const uint64_t begin=end>24*second?std::max(phone.front().timestamp_ns,end-24*second):phone.front().timestamp_ns;
  Signal ps,gs;std::vector<double> periods;
  for(size_t i=1;i<phone.size();++i) {
    if(phone[i-1].timestamp_ns<begin) continue;
    const double dt=seconds_from(phone[i].timestamp_ns,phone[i-1].timestamp_ns);
    double dot=0;for(size_t j=0;j<4;++j)dot+=phone[i].rotation_xyzw[j]*phone[i-1].rotation_xyzw[j];
    const double speed=2*std::acos(std::clamp(std::abs(dot),0.0,1.0))/dt;
    ps.time.push_back(seconds_from(phone[i-1].timestamp_ns,pa)+.5*dt);ps.value.push_back(speed);
    ps.valid.push_back(phone[i].tracking_normal&&phone[i-1].tracking_normal&&dt<=.05&&std::isfinite(speed)&&speed<12);
    if(dt>0&&dt<=.05) periods.push_back(dt);
  }
  for(const auto& s:gyro) {gs.time.push_back(seconds_from(s.timestamp_ns,la));gs.value.push_back(s.speed);gs.valid.push_back(true);}
  if(ps.time.size()<100 || ps.time.back()-ps.time.front()<11.9 || gs.time.back()-gs.time.front()<12) return result;
  const auto pg=resample(ps,ps.time.front(),ps.time.back(),.05);
  const auto gg=resample(gs,gs.time.front(),gs.time.back(),.03);
  if(pg.value.empty()||gg.value.empty())return result;
  const size_t split=size_t(pg.value.size()*.65);
  std::vector<double> train,validation;
  for(size_t i=0;i<pg.value.size();++i)if(pg.valid[i])(i<split?train:validation).push_back(pg.value[i]);
  if(train.size()<600||validation.size()<300)return result;
  if(!excited(train)||!excited(validation)||!excited(gs.value)) {result.reason="insufficient_excitation";return result;}
  const uint64_t ref=begin+(end-begin)/2;
  double center=0;
  if(previous) {
    const double offset=double(previous->fit.offset_ns)+previous->drift_ppm*1e3*seconds_from(ref,previous->fit.reference_phone_ns);
    center=seconds_from(pa,la)+offset*1e-9;
  }
  const double radius=wide?5:.25,step=.002;
  const size_t count=size_t(std::round(2*radius/step))+1;
  std::vector<double> scores(count),reserved(count);
  size_t best=0,heldout=0;
  for(size_t i=0;i<count;++i) {
    const double shift=center-radius+double(i)*step;
    scores[i]=correlation(pg,gg,0,split,shift);reserved[i]=correlation(pg,gg,split,pg.value.size(),shift);
    if(scores[i]>scores[best])best=i;if(reserved[i]>reserved[heldout])heldout=i;
  }
  result.train=scores[best];result.validation=reserved[best];
  double rival=-2;
  for(size_t i=0;i<count;++i)if(std::abs(double(i)-double(best))*step>=.15)rival=std::max(rival,scores[i]);
  result.margin=scores[best]-rival;
  const double disagreement=std::abs(double(best)-double(heldout))*step;
  if(best==0||best+1==count) {result.reason="search_boundary";return result;}
  if(scores[best]<.85||reserved[best]<.8) {result.reason="correlation_rejected";return result;}
  if(result.margin<.03) {result.reason="ambiguous_motion";return result;}
  if(disagreement>.020000001) {result.reason="heldout_disagreement";return result;}
  size_t left=best,right=best;
  while(left>0&&scores[left-1]>=scores[best]-.005)--left;
  while(right+1<count&&scores[right+1]>=scores[best]-.005)++right;
  const double uncertainty=std::max({.5*double(right-left)*step,.5*median(periods),disagreement,step});
  const long double offset=static_cast<long double>(la)-static_cast<long double>(pa)+
      std::round((center-radius+double(best)*step)*1e9);
  if(offset < -0x1p63L || offset >= 0x1p63L) {result.reason="offset_overflow";return result;}
  result.accepted=true;result.reason="motion_fit_accepted";result.offset_ns=int64_t(offset);
  result.uncertainty_ns=uint64_t(std::ceil(uncertainty*1e9));result.reference_phone_ns=ref;result.last_phone_ns=end;
  return result;
}

void ContinuousCameraSync::run() {
  for(;;) {
    std::vector<sensors::CameraMotionSample> phone;std::vector<Gyro> gyro;
    uint64_t epoch,pa,la;std::optional<Model> previous;bool wide;
    {
      std::unique_lock lock(mutex_);wake_.wait(lock,[this]{return stopping_||pending_;});
      if(stopping_)return;
      pending_=false;busy_=true;epoch=epoch_;pa=phone_anchor_;la=lidar_anchor_;
      phone.assign(phone_.begin(),phone_.end());gyro.assign(gyro_.begin(),gyro_.end());
      previous=model_;wide=!model_||failed_fits_>=2;
    }
    const auto candidate=fit(phone,gyro,pa,la,previous,wide);
    {
      std::lock_guard lock(mutex_);
      if(epoch==epoch_) {
        if(candidate.accepted) {
          Model model{.fit=candidate,.updated=now_()};
          // Non-overlapping anchors avoid treating highly overlapping windows
          // as independent evidence about drift. No sqrt(N) certainty claim.
          if(drift_history_.empty() || candidate.reference_phone_ns-drift_history_.back().reference_phone_ns>=24*second)
            drift_history_.push_back(candidate);
          while(drift_history_.size()>32)drift_history_.pop_front();
          if(drift_history_.size()>=4) {
            const auto& first=drift_history_.front();
            const double span=seconds_from(candidate.reference_phone_ns,first.reference_phone_ns);
            if(span>=72) {
              double sx=0,sy=0,sxx=0,sxy=0,max_uncertainty=double(candidate.uncertainty_ns);
              for(const auto& f:drift_history_) {
                const double x=seconds_from(f.reference_phone_ns,first.reference_phone_ns);
                const double y=double(f.offset_ns-first.offset_ns)*1e-9;
                sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;max_uncertainty=std::max(max_uncertainty,double(f.uncertainty_ns));
              }
              const double n=double(drift_history_.size()),den=sxx-sx*sx/n;
              const double ppm=(sxy-sx*sy/n)/den*1e6;
              if(std::isfinite(ppm)&&std::abs(ppm)<=500) {
                model.drift_ppm=ppm;
                model.drift_uncertainty_ppm=std::max(50.0,2*max_uncertainty*1e-3/span);
              }
            }
          }
          model_=model;failed_fits_=0;state_="synchronized";reason_=candidate.reason;
        } else {
          ++failed_fits_;reason_=candidate.reason;
          // Quiet windows do not erase a useful model. Contradictory excited
          // motion pauses association immediately pending a fresh wide fit.
          if(!model_)state_="waiting_motion";
          else if(candidate.reason!="insufficient_excitation"&&candidate.reason!="insufficient_samples")state_="reacquiring";
        }
      }
      busy_=false;idle_.notify_all();
    }
  }
}

CameraSyncEstimate ContinuousCameraSync::estimate(uint64_t timestamp) const {
  std::lock_guard lock(mutex_);
  CameraSyncEstimate out;out.epoch=epoch_;out.state=state_;out.reason=reason_;
  if(!model_ || !last_image_)return out;
  if(!timestamp)timestamp=*last_image_;
  const auto& m=*model_;
  out.training_correlation=m.fit.train;out.validation_correlation=m.fit.validation;out.peak_margin=m.fit.margin;out.drift_ppm=m.drift_ppm;
  const double delta=seconds_from(timestamp,m.fit.reference_phone_ns);
  const long double predicted=static_cast<long double>(m.fit.offset_ns)+m.drift_ppm*delta*1e3;
  if(predicted < -0x1p63L || predicted >= 0x1p63L){out.reason="offset_overflow";return out;}
  out.offset_ns=int64_t(std::round(predicted));
  const auto now=now_();
  const auto wall_age=std::chrono::duration_cast<std::chrono::nanoseconds>(now-m.updated).count();
  const uint64_t sensor_age=*last_image_>m.fit.last_phone_ns?*last_image_-m.fit.last_phone_ns:0;
  out.age_ns=std::max(sensor_age,uint64_t(std::max<int64_t>(0,wall_age)));
  // Extrapolation and old telemetry only increase uncertainty; never silently
  // reuse a stale good score as permission for new color associations.
  const double age_seconds=std::max(std::abs(delta),double(out.age_ns)*1e-9);
  out.uncertainty_ns=m.fit.uncertainty_ns+uint64_t(std::ceil(age_seconds*m.drift_uncertainty_ppm*1e3));
  if(now-camera_received_>std::chrono::seconds(2)||now-gyro_received_>std::chrono::seconds(2)) {
    out.state="stale";out.reason="motion_telemetry_stale";return out;
  }
  if(out.uncertainty_ns>=50'000'000) {out.state="stale";out.reason="drift_uncertainty_budget";return out;}
  if(state_=="reacquiring")return out;
  out.ready=true;out.state="synchronized";return out;
}
}  // namespace atlas::slam

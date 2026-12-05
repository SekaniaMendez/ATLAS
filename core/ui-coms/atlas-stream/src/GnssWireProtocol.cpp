#include <atlas/ui/GnssWireProtocol.hpp>
#include <bit>
#include <cmath>
#include <set>
#include <stdexcept>
#include <type_traits>

namespace atlas::ui::wire {
namespace {
template <typename T> void integer(std::vector<std::byte>& out, T value) {
  using U = std::make_unsigned_t<T>;
  for (size_t i=0;i<sizeof(T);++i) out.push_back(std::byte((static_cast<U>(value) >> (8*i)) & 255));
}
void number(std::vector<std::byte>& out, float x) { integer(out, std::bit_cast<uint32_t>(x)); }
}
std::vector<std::byte> encode_control_points(const ControlPointSnapshot& snapshot, uint32_t sequence) {
  if (snapshot.points.size() > kGnssMaximumPoints ||
      (snapshot.coordinate_frame != ControlPointFrame::SlamLocal && snapshot.coordinate_frame != ControlPointFrame::EnuLocal))
    throw std::invalid_argument("Invalid GNSS control point frame or count");
  std::set<uint32_t> ids;
  for (const auto& p : snapshot.points) {
    const auto state = p.flags & 7U;
    if (!p.id || !ids.insert(p.id).second || (p.flags & ~15U) ||
        (state != kControlAccepted && state != kControlValidation && state != kControlRejected) ||
        !std::isfinite(p.sigma_horizontal_m) || p.sigma_horizontal_m < 0 ||
        !std::isfinite(p.sigma_vertical_m) || p.sigma_vertical_m < 0 ||
        !std::isfinite(p.residual_m) || p.residual_m < 0)
      throw std::invalid_argument("Invalid GNSS control metadata");
    for (const auto x : p.position_m) if (!std::isfinite(x))
      throw std::invalid_argument("Invalid metric GNSS control position");
  }
  const auto count = static_cast<uint32_t>(snapshot.points.size());
  const auto payload = static_cast<uint32_t>(kGnssPrefixSize + count*kGnssPointSize);
  std::vector<std::byte> out; out.reserve(kHeaderSize + payload);
  integer(out,kMagic); integer(out,kProtocolVersion); integer(out,uint16_t(MessageType::SensorStatus));
  integer(out,payload); integer(out,sequence); integer(out,snapshot.timestamp_ns);
  integer(out,count); integer(out,kSensorStatusGnss);
  integer(out,kGnssVersion); integer(out,uint16_t(1));
  integer(out,static_cast<uint32_t>(snapshot.coordinate_frame)); integer(out,count); integer(out,uint32_t(0));
  for (const auto& p : snapshot.points) {
    integer(out,p.id); integer(out,p.flags); integer(out,p.timestamp_ns);
    for (float x : p.position_m) number(out,x);
    number(out,p.sigma_horizontal_m); number(out,p.sigma_vertical_m); number(out,p.residual_m);
  }
  return out;
}
} // namespace atlas::ui::wire

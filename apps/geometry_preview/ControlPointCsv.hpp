#pragma once
#include <atlas/ui/GnssWireProtocol.hpp>
#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace atlas::preview {
// Portable SHA-256 of the exact PLY bytes. No shell command or external process.
inline std::string cloud_sha256(const std::filesystem::path& path) {
  constexpr std::array<uint32_t,64> k = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
  std::array<uint32_t,8> h = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
  auto block = [&](const std::array<unsigned char,64>& b) {
    std::array<uint32_t,64> w{};
    for (size_t i=0;i<16;++i) w[i]=(uint32_t(b[4*i])<<24)|(uint32_t(b[4*i+1])<<16)|(uint32_t(b[4*i+2])<<8)|b[4*i+3];
    for (size_t i=16;i<64;++i) {
      const auto x=w[i-15], y=w[i-2];
      w[i]=w[i-16]+(std::rotr(x,7)^std::rotr(x,18)^(x>>3))+w[i-7]+(std::rotr(y,17)^std::rotr(y,19)^(y>>10));
    }
    auto a=h[0],b0=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],v=h[7];
    for (size_t i=0;i<64;++i) {
      const auto t1=v+(std::rotr(e,6)^std::rotr(e,11)^std::rotr(e,25))+((e&f)^(~e&g))+k[i]+w[i];
      const auto t2=(std::rotr(a,2)^std::rotr(a,13)^std::rotr(a,22))+((a&b0)^(a&c)^(b0&c));
      v=g;g=f;f=e;e=d+t1;d=c;c=b0;b0=a;a=t1+t2;
    }
    h[0]+=a;h[1]+=b0;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=v;
  };
  std::ifstream file(path,std::ios::binary);
  if (!file) throw std::runtime_error("Cannot hash source cloud");
  std::array<unsigned char,64> b{}; uint64_t bytes=0;
  while (file.read(reinterpret_cast<char*>(b.data()),64)) { block(b);bytes+=64; }
  if (file.bad()) throw std::runtime_error("Source cloud read failed while hashing");
  const auto n=static_cast<size_t>(file.gcount());bytes+=n;
  std::fill(b.begin()+static_cast<std::ptrdiff_t>(n),b.end(),0);b[n]=0x80;
  if (n>=56) { block(b);b.fill(0); }
  const auto bits=bytes*8;
  for(size_t i=0;i<8;++i)b[63-i]=static_cast<unsigned char>(bits>>(8*i));
  block(b);std::ostringstream out;out<<std::hex<<std::setfill('0');
  for(auto value:h)out<<std::setw(8)<<value;
  return out.str();
}
inline std::vector<std::string> csv_fields(std::string line) {
  if (!line.empty() && line.back()=='\r') line.pop_back();
  if(line.size()>16384)throw std::runtime_error("Control CSV row too long");
  std::vector<std::string> result;size_t i=0;
  do {
    std::string value;
    if(i<line.size() && line[i]=='"') {
      ++i;bool closed=false;
      while(i<line.size()) {
        if(line[i]=='"') { ++i;if(i<line.size()&&line[i]=='"'){value+='"';++i;}else{closed=true;break;} }
        else value+=line[i++];
      }
      if(!closed || (i<line.size()&&line[i]!=','))throw std::runtime_error("Malformed quoted control CSV");
    } else while(i<line.size()&&line[i]!=',') {
      if(line[i]=='"')throw std::runtime_error("Malformed control CSV quote");
      value+=line[i++];
    }
    result.push_back(value);
    if(i==line.size())break;
    ++i;if(i==line.size()){result.emplace_back();break;}
  } while(i<line.size());
  return result;
}
inline ui::wire::ControlPointSnapshot read_control_points(const std::filesystem::path& csv,
                                                         const std::filesystem::path& cloud) {
  std::ifstream input(csv);std::string line;
  if(!input||!std::getline(input,line))throw std::runtime_error("Cannot read control point CSV");
  const auto header=csv_fields(line);std::map<std::string,size_t> columns;
  for(size_t i=0;i<header.size();++i)if(!columns.emplace(header[i],i).second)throw std::runtime_error("Duplicate control CSV column");
  for(const auto name: {"id","timestamp_ns","x_m","y_m","z_m","quality","state","sigma_horizontal_m",
                       "sigma_vertical_m","residual_m","coordinate_frame","source_cloud_sha256"})
    if(!columns.contains(name))throw std::runtime_error(std::string("Missing control CSV column: ")+name);
  const auto expected_hash=cloud_sha256(cloud);
  ui::wire::ControlPointSnapshot result;std::set<std::string> ids;std::string frame;
  while(std::getline(input,line)) {
    if(result.points.size()>=ui::wire::kGnssMaximumPoints)throw std::runtime_error("Too many control points");
    const auto fields=csv_fields(line);
    if(fields.size()!=header.size())throw std::runtime_error("Invalid control CSV column count");
    auto text=[&](const char* key)->const std::string&{return fields[columns.at(key)];};
    auto number=[&](const char* key){size_t used=0;const auto value=std::stof(text(key),&used);
      if(used!=text(key).size()||!std::isfinite(value))throw std::runtime_error("Non-finite/invalid control coordinate or quality");return value;};
    const auto row_frame=text("coordinate_frame");
    if((row_frame!="slam_local"&&row_frame!="enu_local_m")||(!frame.empty()&&frame!=row_frame))
      throw std::runtime_error("Control points require one matching metric local frame, never latitude/longitude");
    frame=row_frame;
    if(text("source_cloud_sha256")!=expected_hash)throw std::runtime_error("Control points do not match this PLY SHA-256");
    if(text("id").empty()||!ids.insert(text("id")).second)throw std::runtime_error("Duplicate/empty control point ID");
    ui::wire::ControlPoint p;p.id=static_cast<uint32_t>(result.points.size()+1);
    const auto& timestamp=text("timestamp_ns");const auto parsed=std::from_chars(timestamp.data(),timestamp.data()+timestamp.size(),p.timestamp_ns);
    if(parsed.ec!=std::errc{}||parsed.ptr!=timestamp.data()+timestamp.size())throw std::runtime_error("Invalid control timestamp");
    if(text("quality")!="rtk_fixed")throw std::runtime_error("Expected explicitly classified RTK fixed controls");
    p.flags=ui::wire::kControlRtkFixed;
    if(text("state")=="accepted")p.flags|=ui::wire::kControlAccepted;
    else if(text("state")=="validation")p.flags|=ui::wire::kControlValidation;
    else if(text("state")=="rejected")p.flags|=ui::wire::kControlRejected;
    else throw std::runtime_error("Unknown control acceptance state");
    p.position_m={number("x_m"),number("y_m"),number("z_m")};
    p.sigma_horizontal_m=number("sigma_horizontal_m");p.sigma_vertical_m=number("sigma_vertical_m");p.residual_m=number("residual_m");
    result.points.push_back(p);
  }
  if(input.bad())throw std::runtime_error("Control CSV read failed");
  if(result.points.empty())throw std::runtime_error("Control CSV has no frame-bound observations");
  result.coordinate_frame=frame=="enu_local_m"?ui::wire::ControlPointFrame::EnuLocal:ui::wire::ControlPointFrame::SlamLocal;
  (void)ui::wire::encode_control_points(result,0); // Shared bounds/finite/sigma validation before any server starts.
  return result;
}
} // namespace atlas::preview

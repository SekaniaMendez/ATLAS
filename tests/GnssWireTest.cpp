#include <atlas/ui/GnssWireProtocol.hpp>
#include "../apps/geometry_preview/ControlPointCsv.hpp"
#include <chrono>
#include <iostream>
#include <limits>

using namespace atlas::ui::wire;
namespace {
void check(bool value) { if(!value)throw std::runtime_error("GNSS wire/CSV regression"); }
template<class T>T integer(const std::vector<std::byte>& bytes,size_t at){T value=0;for(size_t i=0;i<sizeof(T);++i)value|=T(std::to_integer<unsigned>(bytes.at(at+i)))<<(8*i);return value;}
ControlPointSnapshot fixture(){ControlPointSnapshot s;s.coordinate_frame=ControlPointFrame::EnuLocal;s.timestamp_ns=900;
 s.points={{7,kControlAccepted|kControlRtkFixed,800,{2,-3,4},.01F,.02F,.03F}};return s;}
template<class F>void rejects(F change){auto sample=fixture();change(sample);bool failed=false;
try{(void)encode_control_points(sample,2);}catch(const std::invalid_argument&){failed=true;}check(failed);}
}
int main(int argc,char** argv){
 const auto bytes=encode_control_points(fixture(),42);
 check(bytes.size()==88&&integer<uint32_t>(bytes,0)==kMagic&&integer<uint32_t>(bytes,28)==3);
 check(integer<uint32_t>(bytes,8)==56&&integer<uint32_t>(bytes,24)==1&&integer<uint16_t>(bytes,32)==1);
 check(integer<uint32_t>(bytes,36)==2&&integer<uint32_t>(bytes,40)==1&&integer<uint32_t>(bytes,48)==7);
 check(integer<uint32_t>(bytes,52)==9&&integer<uint64_t>(bytes,56)==800);
 check(encode_control_points({},43).size()==48);
 rejects([](auto&s){s.points.push_back(s.points[0]);});
 rejects([](auto&s){s.points[0].flags=3;});
 rejects([](auto&s){s.points[0].flags=32;});
 rejects([](auto&s){s.points[0].sigma_horizontal_m=-1;});
 rejects([](auto&s){s.points[0].position_m[1]=std::numeric_limits<float>::quiet_NaN();});
 rejects([](auto&s){s.coordinate_frame=static_cast<ControlPointFrame>(0);});
 rejects([](auto&s){s.points.resize(kGnssMaximumPoints+1);});
 auto dir=std::filesystem::temp_directory_path()/std::filesystem::path("atlas-gnss-wire-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
 std::filesystem::create_directory(dir);const auto cloud=dir/"fixture.ply",csv=dir/"controls.csv";
 auto write=[&](const std::filesystem::path&p,const std::string&v){std::ofstream f(p,std::ios::binary);f<<v;check(f.good());};
 write(cloud,"");check(atlas::preview::cloud_sha256(cloud)=="e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
 write(cloud,"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq");
 check(atlas::preview::cloud_sha256(cloud)=="248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
 write(cloud,std::string(64,'a'));check(atlas::preview::cloud_sha256(cloud)=="ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb");
 write(cloud,"abc");const auto hash=atlas::preview::cloud_sha256(cloud);
 check(hash=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
 const std::string header="id,timestamp_ns,x_m,y_m,z_m,quality,state,sigma_horizontal_m,sigma_vertical_m,residual_m,coordinate_frame,source_cloud_sha256\r\n";
 auto row=[&](std::string frame,std::string digest,std::string sigma="0.01"){return "\"GNSS,1\",800,2,-3,4,rtk_fixed,accepted,"+sigma+",0.02,0.03,"+frame+","+digest+"\r\n";};
 write(csv,header+row("enu_local_m",hash));const auto loaded=atlas::preview::read_control_points(csv,cloud);
 check(loaded.points.size()==1&&loaded.coordinate_frame==ControlPointFrame::EnuLocal&&loaded.points[0].position_m[1]==-3);
 for(const auto& bad:{row("latitude_longitude",hash),row("enu_local_m",std::string(64,'0')),row("enu_local_m",hash,"-1"),row("enu_local_m",hash,"nan")}){
  write(csv,header+bad);bool failed=false;try{(void)atlas::preview::read_control_points(csv,cloud);}catch(const std::exception&){failed=true;}check(failed);
 }
 std::filesystem::remove_all(dir);
 if(argc==2){std::ofstream out(argv[1],std::ios::binary);out.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());check(out.good());}
 std::cout<<"GNSS wire bounds, frame/hash matching and portable SHA-256 passed\n";
}

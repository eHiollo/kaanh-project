#include "ee_kinematics.hpp"
#include "model_sample.hpp"
#include <fstream>
#include <iostream>
#include <cstdlib>
#include <new>
static bool forbid_heap=false;
void* operator new(std::size_t n){if(forbid_heap)std::abort();if(auto p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{std::free(p);}
void operator delete(void* p,std::size_t)noexcept{std::free(p);}
using namespace timed_aj;
void require(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
int main(int argc,char** argv){try{
 if(argc!=2)return 2;
 std::ifstream in(argv[1]);std::string xml((std::istreambuf_iterator<char>(in)),{});
 const auto begin=xml.find("<MultiModel"),end=xml.find("</MultiModel>",begin);require(begin!=std::string::npos&&end!=std::string::npos,"missing MultiModel");
 const auto model_xml=xml.substr(begin,end+13-begin);
 Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-7;l.pmax[j]=7;}
 EeKinematics k(model_xml,sample_initial,l);
 auto poses=k.forward(sample_initial);
 // Independent fixture: a zero-offset SDK marker is the flange reference.
 // This catches selecting tool0 accidentally even when FK/IK roundtrips succeed.
 auto flange_xml=model_xml;unsigned changed=0;
 for(std::size_t pos=0;(pos=flange_xml.find("<Marker name=\"tool1\"",pos))!=std::string::npos;){
     const auto b=flange_xml.find("pe=\"",pos)+4,e=flange_xml.find('"',b);
     require(e!=std::string::npos,"missing tool1 calibration");flange_xml.replace(b,e-b,"{0,0,0,0,0,0}");++changed;++pos;
 }
 require(changed==2,"both arms need calibrated tool1");
 EeKinematics flange(flange_xml,sample_initial,l);const auto flange_poses=flange.forward(sample_initial);
 for(unsigned arm=0;arm<2;++arm){
     double pm[16];aris::dynamic::s_pq2pm(flange_poses[arm].data(),pm);
     for(unsigned j=0;j<3;++j)require(std::abs(poses[arm][j]-flange_poses[arm][j]-.295*pm[j*4+2])<1e-9,"tool1 must use SDK calibration, 295mm along flange Z");
 }
 auto missing=model_xml;
 for(std::size_t pos=0;(pos=missing.find("name=\"tool1\"",pos))!=std::string::npos;pos+=20)missing.replace(pos,12,"name=\"disabled_tool1\"");
 bool refused=false;try{EeKinematics absent(missing,sample_initial,l);}catch(const std::exception&){refused=true;}
 require(refused,"missing tool1 must not silently fall back to tool0");
 Vec q;auto ret=k.solve(poses,q);std::cout<<"same-pose IK result="<<ret<<'\n';require(ret==0,"initial pose IK failed");
 for(unsigned j=0;j<axes;++j)require(std::abs(q[j]-sample_initial[j])<1e-7,"wrong IK branch or joint mapping");
 for(const auto& point:sample_positions){auto target=k.forward(point);require(k.solve(target,q)==0,"full30 FK/IK failed");for(unsigned j=0;j<axes;++j)require(std::abs(point[j]-q[j])<1e-6,"full30 branch mismatch");}
 auto right=sample_initial;right[0]+=.01;auto p0=k.forward(sample_initial),p1=k.forward(right);
 for(unsigned j=0;j<7;++j)require(std::abs(p0[1][j]-p1[1][j])<1e-10,"right joints changed left EE");
 auto left=sample_initial;left[6]+=.01;auto p2=k.forward(left);
 for(unsigned j=0;j<7;++j)require(std::abs(p0[0][j]-p2[0][j])<1e-10,"left joints changed right EE");
 double pq[7]={0,0,0,0,0,std::sqrt(.5),std::sqrt(.5)},pm[16];aris::dynamic::s_pq2pm(pq,pm);
 require(std::abs(pm[0])<1e-12&&std::abs(pm[1]+1)<1e-12&&std::abs(pm[4]-1)<1e-12,"SDK quaternion is not xyzw");
 auto flipped=k.forward(k.seed);for(auto& pose:flipped)for(unsigned j=3;j<7;++j)pose[j]=-pose[j];require(k.solve(flipped,q)==0,"quaternion sign changed IK");
 auto near=sample_initial,far=sample_initial;near[0]+=.0002;far[0]+=.05;
 forbid_heap=true;
 for(unsigned i=0;i<1000;++i){require(k.valid_endpoint(sample_initial,near),"near Cartesian endpoint rejected");require(!k.valid_endpoint(sample_initial,far),"out-of-band Cartesian endpoint accepted");}
 forbid_heap=false;
 auto invalid=poses;invalid[0][3]=10;require(!EeKinematics::normalize(invalid),"bad quaternion accepted");
 invalid=poses;invalid[0][0]=100;require(k.solve(invalid,q)!=0,"unreachable pose accepted");
 std::cout<<"PASS independent-model full30 FK/IK, physical mapping, branch continuity, invalid/unreachable rejection; no SDK init or hardware\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

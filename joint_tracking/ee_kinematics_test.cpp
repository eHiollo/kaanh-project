#include "ee_kinematics.hpp"
#include "model_sample.hpp"
#include <fstream>
#include <iostream>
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
 auto invalid=poses;invalid[0][3]=10;require(!EeKinematics::normalize(invalid),"bad quaternion accepted");
 invalid=poses;invalid[0][0]=100;require(k.solve(invalid,q)!=0,"unreachable pose accepted");
 std::cout<<"PASS independent-model full30 FK/IK, physical mapping, branch continuity, invalid/unreachable rejection; no SDK init or hardware\n";
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

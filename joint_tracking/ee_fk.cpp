// Offline FK converter for input joint CSV; never initializes a controller.
#include "ee_kinematics.hpp"
#include "model_sample.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
using namespace timed_aj;
int main(int argc,char** argv){try{
 if(argc!=4)return 2;std::ifstream source(argv[1]);std::string xml((std::istreambuf_iterator<char>(source)),{});
 const auto b=xml.find("<MultiModel"),e=xml.find("</MultiModel>",b);if(b==std::string::npos||e==std::string::npos)return 3;
 Limits l;for(unsigned j=0;j<axes;++j){l.pmin[j]=-7;l.pmax[j]=7;}
 EeKinematics fk(xml.substr(b,e+13-b),sample_initial,l);
 std::ifstream input(argv[2]);std::ofstream output(argv[3]);output<<std::setprecision(17);
 std::string row;while(std::getline(input,row)){
  std::istringstream line(row);Vec q{};std::string field;
  for(unsigned j=0;j<axes;++j){if(!std::getline(line,field,','))return 4;q[j]=std::stod(field);}
  auto poses=fk.forward(q);bool first=true;for(auto pose:poses)for(double x:pose){if(!first)output<<',';first=false;output<<x;}output<<'\n';
 }
 return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

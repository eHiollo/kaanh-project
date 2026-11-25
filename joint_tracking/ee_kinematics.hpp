#pragma once
#include "aris.hpp"
#include "timed_types.hpp"
#include <memory>
#include <stdexcept>
#include <string>

namespace timed_aj {
using EePose=std::array<double,7>; // x,y,z [m], quaternion x,y,z,w
using EePoses=std::array<EePose,2>; // physical ee0/right, ee1/left
class EeKinematics {
    std::unique_ptr<aris::dynamic::MultiModel> model_;
    std::array<aris::dynamic::Model*,2> arms_{};
    std::array<aris::dynamic::GeneralMotion*,2> ees_{};
public:
    Vec seed{},goal{};EePoses pose_goal{};Limits limits{};
    explicit EeKinematics(const std::string& xml,const Vec& initial,const Limits& l):limits(l){
        model_=std::make_unique<aris::dynamic::MultiModel>();
        aris::core::fromXmlString(*model_,xml);model_->init();
        if(model_->subModels().size()!=2||model_->inputPosSize()!=12)throw std::runtime_error("timed_ee requires two six-axis arms");
        for(unsigned i=0;i<2;++i){
            arms_[i]=dynamic_cast<aris::dynamic::Model*>(&model_->subModels()[i]);
            if(!arms_[i]||arms_[i]->inputPosSize()!=6||arms_[i]->generalMotionPool().size()!=1)
                throw std::runtime_error("timed_ee unsupported arm model");
            auto* ee=dynamic_cast<aris::dynamic::GeneralMotion*>(&arms_[i]->generalMotionPool()[0]);
            if(!ee)throw std::runtime_error("timed_ee requires six-dimensional GeneralMotion");
            aris::dynamic::Marker *tool=nullptr,*wobj=nullptr;
            for(auto& marker:ee->makI()->fatherPart().markerPool())if(marker.name()=="tool0")tool=&marker;
            for(auto& marker:arms_[i]->ground().markerPool())if(marker.name()=="wobj0")wobj=&marker;
            if(!tool||!wobj)throw std::runtime_error("timed_ee requires tool0 and wobj0");
            ee->setMakI(tool);ee->setMakJ(wobj);ees_[i]=ee;
            auto* solver=dynamic_cast<aris::dynamic::UrInverseKinematicSolver*>(&arms_[i]->solverPool()[0]);
            if(!solver)throw std::runtime_error("timed_ee requires nearest-root UR inverse solver");
            solver->setWhichRoot(8);
        }
        model_->init();seed=goal=initial;
        pose_goal=forward(initial);
    }
    static bool normalize(EePoses& poses) noexcept {
        for(auto& pose:poses){
            for(double x:pose)if(!std::isfinite(x))return false;
            double norm=0;for(unsigned j=3;j<7;++j)norm+=pose[j]*pose[j];
            if(!std::isfinite(norm)||std::abs(norm-1)>.002)return false;
            norm=std::sqrt(norm);for(unsigned j=3;j<7;++j)pose[j]/=norm;
        }
        return true;
    }
    EePoses forward(const Vec& q){
        model_->setInputPos(q.data());
        if(model_->forwardKinematics())throw std::runtime_error("EE forward kinematics failed");
        EePoses result{};
        for(unsigned i=0;i<2;++i){double pm[16];ees_[i]->updP();ees_[i]->getMpm(pm);aris::dynamic::s_pm2pq(pm,result[i].data());}
        return result;
    }
    // NRT receiver only; the live SDK model is never modified here.
    int solve(EePoses poses,Vec& result){
        if(!normalize(poses))return InvalidInput;
        model_->setInputPos(seed.data());if(model_->forwardKinematics())return 10;
        for(unsigned i=0;i<2;++i){double pm[16];aris::dynamic::s_pq2pm(poses[i].data(),pm);ees_[i]->setMpm(pm);}
        if(model_->inverseKinematics())return 10;
        model_->getInputPos(result.data());
        constexpr double tau=6.2831853071795864769;
        for(unsigned j=0;j<axes;++j){
            if(!std::isfinite(result[j]))return 10;
            result[j]+=tau*std::round((seed[j]-result[j])/tau);
            if(result[j]<limits.pmin[j]||result[j]>limits.pmax[j])return PositionLimit;
            if(std::abs(result[j]-seed[j])>.35)return 11;
        }
        // FK residual catches solver conventions and invalid roots explicitly.
        auto actual=forward(result);
        for(unsigned i=0;i<2;++i){
            double p2=0,dot=0;for(unsigned j=0;j<3;++j)p2+=std::pow(actual[i][j]-poses[i][j],2);
            for(unsigned j=3;j<7;++j)dot+=actual[i][j]*poses[i][j];
            if(std::sqrt(p2)>1e-6||1-std::abs(dot)>1e-8)return 10;
        }
        seed=goal=result;pose_goal=poses;return None;
    }
};
}

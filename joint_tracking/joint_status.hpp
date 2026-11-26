#pragma once
#include "fixed_a.hpp"
namespace timed_aj {
// An idle test/init/EE result is history, not the configuration of the next joint stream.
// Keep the completed result available without presenting it as an active joint plan.
template<class Json> Json mode_startup_status(Json result,bool ee){
    if(result.at("active").template get<bool>())return result;
    if(result.at("control_space")== (ee?"ee":"joint")&&result.at("input_source")=="udp"&&result.at("parameter_policy")=="fixed_A")return result;
    const auto previous=result;
    result["last_execution"]=previous;
    result["status_scope"]=ee?"idle_ee_startup_defaults":"idle_joint_startup_defaults";
    result["implementation"]=ee?"joint_tracking.TimedEe":"joint_tracking.TimedAj";result["control_space"]=ee?"ee":"joint";
    result["parameter_policy"]="fixed_A";result["tracking_profile"]="capture_fast";
    result["gap_policy"]="hold_and_resume";result["reference_policy"]="finite_endpoint_capture";
    result["input_source"]="udp";result["input_points"]=0;result["input_scale"]=1.;
    for(auto key:{"active","ready","accepting","waiting_for_input","hold_transition","end_received","final_reference_reached","stop_requested"})result[key]=false;
    for(auto key:{"reason","received","consumed","duplicates","rejected","queue_depth","constraint_cycles","hold_count"})result[key]=0;
    result["state"]=Stopped;result["model_s"]=-1.;result["pause_s"]=0.;
    result["parameters"]={{"omega",fixed_a::omega},{"velocity_ff",fixed_a::velocity_ff},{"acceleration_ff",fixed_a::acceleration_ff},
        {"velocity_bandwidth_hz",fixed_a::bandwidth},{"terminal_ff_time_s",fixed_a::terminal},{"startup_ff_time_s",fixed_a::startup},
        {"delay_s",0.},{"jerk_deg_s3",12000.},{"endpoint_capture_mode",2},{"endpoint_tolerance_deg",ee?.3:.5}};
    auto& limits=result["motion_limits"];limits["source"]="fixed_A";
    for(unsigned j=0;j<axes;++j){
        limits["velocity_min_deg_s"][j]=-fixed_a::velocity_deg_s[j];limits["velocity_max_deg_s"][j]=fixed_a::velocity_deg_s[j];
        limits["acceleration_min_deg_s2"][j]=-450.;limits["acceleration_max_deg_s2"][j]=450.;limits["jerk_max_deg_s3"][j]=12000.;
    }
    // Keep the global stream counter and actual transport/feedback provenance.
    return result;
}
template<class Json> Json joint_startup_status(Json result){return mode_startup_status(std::move(result),false);}
template<class Json> Json ee_startup_status(Json result){return mode_startup_status(std::move(result),true);}
}

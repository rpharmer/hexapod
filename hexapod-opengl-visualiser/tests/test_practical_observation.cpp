#include "visualiser/robot/practical_local_observation.hpp"
#include <iostream>
#include <stdexcept>
#include <string>

int main(){
    using namespace visualiser::robot;
    const auto require=[](bool ok){if(!ok)throw std::runtime_error("practical observation parser contract");};
    try{
        PracticalLocalObservationView out;
        const std::string prefix=R"({"practical_local_observation":{"role":"observed","active":false,"control_qualified":false,"confidence_qualified":false,"uncertainty_qualified":false,"available":true,"height_m":0.14,"variance_m2":0.0001,"age_us":11000,"reason":"accepted",)";
        const auto valid=prefix+R"("uncertainty_scope":"local_joint_exposure_ci","height_frame":"ground_clearance","velocity_frame":"world_xy","world_velocity_mps":[0.08,-0.04],"joint_covariance":[0.0001,0.00001,0,0.00001,0.0002,0,0,0,0.0002]}})";
        require(ParsePracticalLocalObservation(valid,out)&&out.present&&out.available&&out.joint_ci);
        require(out.world_velocity_mps[0]>.079&&out.joint_covariance[1]>0);
        auto authority=valid;authority.replace(authority.find("\"active\":false"),14,"\"active\":true");
        require(ParsePracticalLocalObservation(authority,out)&&out.present&&!out.available);
        require(ParsePracticalLocalObservation("{\"practical_local_observation\":{}}",out)&&!out.available);
        require(!ParsePracticalLocalObservation("{}",out)&&!out.present&&!out.available);
        const auto legacy=prefix+R"("uncertainty_scope":"scalar_height_at_assumed_5mm"}})";
        require(ParsePracticalLocalObservation(legacy,out)&&out.available&&!out.joint_ci);
        auto stale=legacy;stale.replace(stale.find("11000"),5,"60000");
        require(ParsePracticalLocalObservation(stale,out)&&!out.available&&out.reason=="stale_observation");
        auto negative=valid;negative.replace(negative.find("0.0001,0.00001"),6,"-0.0001");
        require(ParsePracticalLocalObservation(negative,out)&&!out.available);
        auto heading_prefix=prefix;heading_prefix.replace(heading_prefix.find("11000"),5,"31000");
        const auto heading=heading_prefix+R"("uncertainty_scope":"local_heading_exposure_bound","height_frame":"ground_clearance","velocity_frame":"gravity_aligned_body_heading_at_exposure_midpoint","body_heading_velocity_mps":[0.08,-0.04],"joint_covariance":[0.0001,0.00001,0,0.00001,0.0002,0,0,0,0.0002],"sequence":1,"epoch":1,"exposure_us":20000,"estimate_time_us":1100000,"oldest_fast_time_us":1090000,"oldest_range_time_us":1030000,"range_age_us":91000}})";
        require(ParsePracticalLocalObservation(heading,out)&&out.available&&out.local_heading_exposure&&!out.joint_ci);
        require(out.estimate_time_us==1100000&&out.range_age_us==91000&&out.world_velocity_mps[0]==0&&out.body_heading_velocity_mps[0]==.08);
        require(ParsePracticalLocalObservation(heading,out,1000000)&&out.displayRecent(1000000)&&out.displayRecent(1019000));
        require(!out.displayRecent(1019001)&&!out.displayRecent(999999));
        require(out.estimate_time_us==1100000&&out.oldest_fast_time_us==1090000);
        auto wrong_frame=heading;const std::string frame="gravity_aligned_body_heading_at_exposure_midpoint";
        wrong_frame.replace(wrong_frame.find(frame),frame.size(),"world_xy");
        require(ParsePracticalLocalObservation(wrong_frame,out)&&!out.available);
        auto bad_age=heading;bad_age.replace(bad_age.find("91000"),5,"91001");
        require(ParsePracticalLocalObservation(bad_age,out)&&!out.available);
        const std::string range_field="\"oldest_range_time_us\":1030000",age_field="\"range_age_us\":91000";
        auto stale_range=heading;stale_range.replace(stale_range.find(range_field),range_field.size(),"\"oldest_range_time_us\":900000");
        stale_range.replace(stale_range.find(age_field),age_field.size(),"\"range_age_us\":221000");
        require(ParsePracticalLocalObservation(stale_range,out)&&!out.available);
        require(!ParsePracticalLocalObservation("{}",out)&&!out.local_heading_exposure&&out.estimate_time_us==0);
        std::cout<<"practical observation frame, covariance, stale, authority and reset controls passed\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

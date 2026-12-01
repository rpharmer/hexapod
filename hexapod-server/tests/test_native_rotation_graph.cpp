#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_rotation_graph.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include <iostream>
namespace n=practical_native;
namespace r=native_rotation_graph;
namespace f=native_gait_forward;
void check(bool value,const char* why){if(!value)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure box,double x){return box.lower<=x&&x<=box.upper;}
int main(){try{
    auto model=native_qualification::candidate(false,true);
    model.temporal.attitude_rate_radps=5;model.temporal.gyro_rate_radps2=model.inertial.angular_acceleration_bound_radps2=20;
    unsigned checks=0;
    for(unsigned k=0;k<101;++k){const auto at=1000000+uint64_t(k)*5000;const double t=.005*k;
        // Noncommuting Rz(2t)Rx(3t), w_body=(3,2 sin(3t),2 cos(3t)).
        const auto q=f::product(f::axis({0,0,1},2*t),f::axis({1,0,0},3*t));
        const f::V omega{3,2*std::sin(3*t),2*std::cos(3*t)};
        n::HistorySample raw,attitude;
        for(auto* pair:{&raw,&attitude}){auto& e=pair->timing;e.sequence=k+1;e.clock_domain=model.descriptor.clock_domain;
            e.earliest_end_us=e.latest_end_us=at;e.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;}
        raw.timing.stream=model.descriptor.streams[1];raw.timing.role=hexapod_bridge::timing::Role::ImuRaw;
        attitude.timing.stream=model.descriptor.streams[2];attitude.timing.role=hexapod_bridge::timing::Role::ImuQuaternion;
        raw.values[2]=9.80665;for(size_t j=0;j<3;++j)raw.values[3+j]=omega[j];
        for(size_t j=0;j<4;++j)attitude.values[j]=q[j];
        const auto proof=r::node(model,raw,attitude,at,at+2000);
        const auto truth=f::rotate(f::matrix(q),f::cross(omega,model.inertial.imu_origin_body));
        for(size_t axis=0;axis<3;++axis){check(contains(proof.gyro[axis],omega[axis]),"node gyro misses actual angular rate");++checks;}
        for(size_t axis=0;axis<2;++axis){n::NativeEnclosure value{};
            for(size_t j=0;j<3;++j){value=value+proof.lever_map[3*axis+j]*proof.gyro[j];
                f::V basis{};basis[j]=1;const auto column=f::rotate(f::matrix(q),f::cross(basis,model.inertial.imu_origin_body));
                check(contains(proof.lever_map[3*axis+j],column[axis]),"lever coefficient misses changing-axis geometry");++checks;}
            check(contains(value,truth[axis]),"shared gyro/lever map misses actual velocity");++checks;}
        r::Sources saved;saved.emplace(std::pair{unsigned(raw.timing.role),raw.timing.sequence},raw);
        check(&r::lookup(saved,raw.timing)==&saved.begin()->second,"source lookup changed original evidence");
        auto wrong=raw.timing;wrong.earliest_end_us-=1;
        bool rejected=false;try{(void)r::lookup(saved,wrong);}catch(const std::exception&){rejected=true;}
        check(rejected,"conflicting source ID accepted");
        auto invalid=attitude;invalid.values[0]=invalid.values[1]=invalid.values[2]=invalid.values[3]=0;
        rejected=false;try{(void)r::node(model,raw,invalid,at,at+2000);}catch(const std::exception&){rejected=true;}
        check(rejected,"singular node attitude accepted");
    }
    std::cout<<"native_rotation_graph checks="<<checks<<" noncommuting=true hardware_io=false control_admission=false\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

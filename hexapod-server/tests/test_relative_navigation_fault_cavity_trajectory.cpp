#include "support/relative_navigation_conditional_trajectory.hpp"
#include "support/relative_navigation_gaussian_fault_cavity.hpp"
#include <iostream>
#include <stdexcept>
using namespace test_local::relative_navigation;
namespace cl=conditional_likelihood;
namespace rn=test_local::relative_navigation;
namespace {
size_t checks=0;
void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
ExposureKnot knot(unsigned i){
    ExposureKnot k;k.stream=1;k.sequence=i+2;k.acquisition_us=1000000+uint64_t(i)*10000;k.calibration_revision=7;
    k.mount.configured=k.acquisition_qualified=true;k.mount.position_m={.03,-.015,.01};
    k.height_m=.17;k.body_gyro={0,0,.12};k.known_world_acceleration={.15,-.1,0};return k;
}
}
int main(){try{
    cl::Node node;node.weight=1;node.gain={.1,.2};node.mean={.12,-.04,.003,-.002};
    node.covariance[0][0]=node.covariance[1][1]=.0016;node.covariance[2][2]=.000225;node.covariance[3][3]=.000144;
    cl::TrajectorySettings settings;settings.known_geometry_model_declared=true;settings.maximum_knots=4;
    settings.faults.declared=true;settings.faults.probability=.2;settings.faults.covariance={{{.01,0},{0,.01}}};
    cl::ConditionalTrajectory filter(settings);
    require(filter.start(knot(0),{node})&&filter.predict(knot(1)),"two-knot trajectory did not start");
    const auto before=filter.audit().components.at(0);
    const auto& knots=filter.audit().knots;
    require(knots.size()==2&&before.mean.size()==10,"predict did not make a ten-coordinate two-knot state");
    const size_t n=before.mean.size();
    std::vector<double> projection_x(n),projection_y(n);
    cl::Pair offset{};
    const double span=(knots[1].input.acquisition_us-knots[0].input.acquisition_us)*1e-6;
    const double dt=span,weight=1;
    ExposureMotion xa{},xb{};xa[4]=knots[0].yaw;xb[4]=knots[1].yaw;cl::Pair d{};
    require(ExposureFilter::imageSlice(knots[0].input,knots[1].input,xa,xb,{},d),"image slice rejected the two-knot interval");
    for(size_t axis=0;axis<2;++axis)offset[axis]+=weight*d[axis];
    for(size_t j=0;j<2;++j){xb[j]=dt;cl::Pair unit{};
        require(ExposureFilter::imageSlice(knots[0].input,knots[1].input,xa,xb,{},unit),"velocity slice rejected");
        xb[j]=0;
        for(size_t axis=0;axis<2;++axis){const double value=weight*(unit[axis]-d[axis])/dt;
            (axis?projection_y:projection_x)[4+j]+=value;(axis?projection_y:projection_x)[j]-=value;}}
    require(!rn::projectionFitsTerminalSix(projection_x,projection_y),"live two-knot projection was called terminal-six");
    rn::VariableFaultCavity cavity;cavity.outside_log_kernel=0;cavity.mean=before.mean;
    cavity.covariance.assign(n,std::vector<double>(n));
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)cavity.covariance[i][j]=before.covariance[i][j];
    std::array<std::vector<double>,2> h{std::vector<double>(n),std::vector<double>(n)};
    for(size_t axis=0;axis<2;++axis){const auto& projection=axis?projection_y:projection_x;const double scale=1-before.gain[axis];
        for(size_t i=0;i<n;++i)h[axis][i]=projection[i]*scale;
        h[axis][8+axis]=-1;}
    cl::TrajectoryRecord record;auto& packet=record.packet;packet.stream=2;packet.sequence=1;
    packet.start_us=knots[0].input.acquisition_us;packet.end_us=knots[1].input.acquisition_us;packet.arrival_us=packet.end_us;
    packet.calibration_revision=7;packet.interval_qualified=packet.independent_camera_noise=true;packet.mean_rate={.4,-.2};
    packet.camera_noise={{{.000009,0},{0,.000009}}};
    cavity.observation.resize(2);cavity.observation_mean.assign(2,0);cavity.observation_covariance.assign(2,std::vector<double>(2));
    cavity.cross_covariance.assign(n,std::vector<double>(2));
    for(size_t axis=0;axis<2;++axis){cavity.observation[axis]=packet.mean_rate[axis]-(1-before.gain[axis])*offset[axis];
        for(size_t i=0;i<n;++i)cavity.observation_mean[axis]+=h[axis][i]*before.mean[i];
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)cavity.cross_covariance[i][axis]+=cavity.covariance[i][j]*h[axis][j];}
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)cavity.observation_covariance[a][b]+=h[a][i]*cavity.cross_covariance[i][b];
    cavity.fault_probability={settings.faults.probability};cavity.good_noise={packet.camera_noise};cavity.fault_noise={settings.faults.covariance};
    rn::VariableFaultResult mixture;
    require(rn::evaluateVariableFaultCavity(cavity,mixture)&&mixture.components.size()==2,"live exposure cavity dropped a branch");
    cl::CapturePlan plan;plan.epoch=1;plan.stream=2;plan.calibration_revision=7;plan.slots.push_back({1,packet.start_us,packet.end_us});
    require(filter.beginWindow(plan)&&filter.update(record,packet.end_us),"live two-knot update rejected");
    const auto& after=filter.audit().components;
    require(after.size()==2,"live update did not keep both fault branches");
    for(size_t branch=0;branch<2;++branch){
        for(size_t i=0;i<n;++i){
            require(std::abs(after[branch].mean[i]-mixture.components[branch].mean[i])<1e-8,"live trajectory mean differs from the cavity");
            for(size_t j=0;j<n;++j)require(std::abs(after[branch].covariance[i][j]-mixture.components[branch].covariance[i][j])<1e-8,"live trajectory covariance differs from the cavity");
        }
    }
    const auto published=filter.posterior(packet.end_us);
    require(published.computed&&!published.control_qualified,"published terminal motion was unavailable or gained control");
    for(size_t i=0;i<4;++i){double mix=0;for(const auto& branch:mixture.components)mix+=branch.probability*branch.mean[4+i];
        require(std::abs(mix-published.mean[i])<1e-7,"cavity mixture does not match the published terminal motion");}
    require(filter.predict(knot(2)),"third knot was rejected");
    const auto carried=filter.audit().components;
    require(carried.size()==2&&carried[0].mean.size()==14,"prediction did not carry both fault branches to 14 coordinates");
    cl::TrajectoryRecord second;auto& second_packet=second.packet;second_packet.stream=2;second_packet.sequence=2;
    second_packet.start_us=filter.audit().knots[1].input.acquisition_us;second_packet.end_us=filter.audit().knots[2].input.acquisition_us;
    second_packet.arrival_us=second_packet.end_us;second_packet.calibration_revision=7;
    second_packet.interval_qualified=second_packet.independent_camera_noise=true;second_packet.mean_rate={.25,.15};
    second_packet.camera_noise=packet.camera_noise;
    std::vector<rn::VariableFaultResult> carried_mixtures;
    for(const auto& component:carried){
        const size_t width=component.mean.size();
        std::vector<double> px(width),py(width);cl::Pair carried_offset{};
        const auto& ka=filter.audit().knots[1];const auto& kb=filter.audit().knots[2];
        const double carried_dt=(kb.input.acquisition_us-ka.input.acquisition_us)*1e-6;
        ExposureMotion carried_a{},carried_b{};carried_a[4]=ka.yaw;carried_b[4]=kb.yaw;cl::Pair carried_d{};
        require(ExposureFilter::imageSlice(ka.input,kb.input,carried_a,carried_b,{},carried_d),"second image slice rejected");
        for(size_t axis=0;axis<2;++axis)carried_offset[axis]+=carried_d[axis];
        for(size_t j=0;j<2;++j){carried_b[j]=carried_dt;cl::Pair unit{};
            require(ExposureFilter::imageSlice(ka.input,kb.input,carried_a,carried_b,{},unit),"second velocity slice rejected");
            carried_b[j]=0;
            for(size_t axis=0;axis<2;++axis){const double value=(unit[axis]-carried_d[axis])/carried_dt;
                (axis?py:px)[8+j]+=value;(axis?py:px)[4+j]-=value;}}
        require(!rn::projectionFitsTerminalSix(px,py),"carried exposure was called terminal-six");
        rn::VariableFaultCavity next;next.outside_log_kernel=component.log_weight;next.mean=component.mean;
        next.covariance.assign(width,std::vector<double>(width));
        for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j)next.covariance[i][j]=component.covariance[i][j];
        std::array<std::vector<double>,2> rows{std::vector<double>(width),std::vector<double>(width)};
        for(size_t axis=0;axis<2;++axis){const auto& projection=axis?py:px;const double scale=1-component.gain[axis];
            for(size_t i=0;i<width;++i)rows[axis][i]=projection[i]*scale;
            rows[axis][width-2+axis]=-1;}
        next.observation.resize(2);next.observation_mean.assign(2,0);next.observation_covariance.assign(2,std::vector<double>(2));
        next.cross_covariance.assign(width,std::vector<double>(2));
        for(size_t axis=0;axis<2;++axis){next.observation[axis]=second_packet.mean_rate[axis]-(1-component.gain[axis])*carried_offset[axis];
            for(size_t i=0;i<width;++i)next.observation_mean[axis]+=rows[axis][i]*component.mean[i];
            for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j)next.cross_covariance[i][axis]+=next.covariance[i][j]*rows[axis][j];}
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<width;++i)next.observation_covariance[a][b]+=rows[a][i]*next.cross_covariance[i][b];
        next.fault_probability={settings.faults.probability};next.good_noise={second_packet.camera_noise};next.fault_noise={settings.faults.covariance};
        rn::VariableFaultResult part;
        require(rn::evaluateVariableFaultCavity(next,part)&&part.components.size()==2,"carried exposure cavity dropped a branch");
        carried_mixtures.push_back(std::move(part));
    }
    cl::CapturePlan next_plan;next_plan.epoch=1;next_plan.stream=2;next_plan.calibration_revision=7;
    next_plan.slots.push_back({2,second_packet.start_us,second_packet.end_us});
    require(filter.beginWindow(next_plan)&&filter.update(second,second_packet.end_us),"second live update rejected");
    const auto& carried_after=filter.audit().components;
    require(carried_after.size()==4,"second update did not keep the carried fault history");
    for(size_t prior=0;prior<2;++prior)for(size_t branch=0;branch<2;++branch){
        const auto& live=carried_after[2*prior+branch];const auto& expected=carried_mixtures[prior].components[branch];
        for(size_t i=0;i<live.mean.size();++i){
            require(std::abs(live.mean[i]-expected.mean[i])<1e-7,"carried trajectory mean differs from the cavity");
            for(size_t j=0;j<live.mean.size();++j)require(std::abs(live.covariance[i][j]-expected.covariance[i][j])<1e-7,"carried trajectory covariance differs from the cavity");
        }
    }
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"live_two_knot_update_matches_cavity\":true,\"published_terminal_motion_matches_cavity\":true,\"carried_cross_covariance_matches_second_update\":true,\"original_model_adapter_connected\":false,\"production_connected\":false}\n";
    return 0;
}catch(const std::exception& e){std::cerr<<"fault cavity trajectory: "<<e.what()<<'\n';return 1;}}

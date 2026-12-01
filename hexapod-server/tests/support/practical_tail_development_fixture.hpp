#pragma once
#include "practical_tail_exposure.hpp"
#include "practical_joint_motion_fixture.hpp"

namespace practical_local::tail::development {
// Independent forward renderer constructs the nominal sensor packet. New
// geometry/time, not a stored or reconstructed held-out exposure.
inline body_flow::Bundle fixture(){
    joint::synthetic::Parameters settings;settings.segments_straight=1;
    settings.height_center_m=.175;settings.height_amplitude_m=.006;settings.height_hz=.9;settings.yaw_rate=.18;settings.camera_yaw=-.12;
    const auto raw=joint::synthetic::packet(73,0,settings);
    const auto truth=joint::synthetic::truth(74*.02-.0025,0,settings);
    body_flow::Bundle out;out.sequence=1;out.epoch=1;out.exposure_end_us=raw.exposure_end_us;out.segment_count=1;out.segments[0].duration_us=5000;
    out.camera_x=raw.camera_x;out.camera_y=raw.camera_y;
    out.mean={truth.h,truth.r,truth.p,0,truth.gyro[0],truth.gyro[1],truth.gyro[2],truth.vz,raw.mean[joint::FlowX],raw.mean[joint::FlowY],1,1,0,0,0,.04,-.03,.08};
    const joint::InputVector sd{.007071067811865476,.002,.002,.003,.004,.004,.004,.015,.02,.02,.005,.005,0,0,0,.001,.001,.001};
    for(size_t i=0;i<joint::kInputs;++i)out.covariance[i][i]=sd[i]*sd[i];
    out.covariance[body_flow::Height][body_flow::VerticalVelocity]=out.covariance[body_flow::VerticalVelocity][body_flow::Height]=.5*sd[body_flow::Height]*sd[body_flow::VerticalVelocity];
    out.covariance[body_flow::Roll][body_flow::GyroY]=out.covariance[body_flow::GyroY][body_flow::Roll]=.2*sd[body_flow::Roll]*sd[body_flow::GyroY];
    return out;
}
} // namespace practical_local::tail::development

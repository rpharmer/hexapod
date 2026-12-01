#pragma once
#include "demo/matrix_lidar_sim.hpp"
#include "physics_sensor_acquisition_protocol.hpp"
#include <limits>

namespace minphys3d::demo {
namespace acquisition=physics_sim::acquisition;
struct NativeImageRate {
    acquisition::Validity validity{acquisition::Validity::Invalid};
    double depth{};std::array<double,2> radians_per_second{};
};
// Unquantised optical image rate sampled from actual plant geometry/twist.
NativeImageRate SampleNativeImageRate(const World&,const HexapodSceneObjects&,
    const TerrainPatch&,const std::array<double,3>& camera_m);

// One explicit subscriber; no work on the default (unsubscribed) serve path.
// Exposure quadrature uses actual successful substep endpoints, not a final
// endpoint-rate proxy. A partial/failed step invalidates the whole stream.
class NativeSensorSampler {
public:
    explicit NativeSensorSampler(acquisition::BootId boot):boot_(boot){}
    void invalidate();
    bool active()const{return active_;}
    const std::array<double,3>& cameraMount()const{return configuration_.camera_m;}
    acquisition::Reply query(const acquisition::Query&,uint32_t latest_step,
        const World&,const HexapodSceneObjects&,const TerrainPatch&);
    void addSubstep(const NativeImageRate& before,const NativeImageRate& after,double dt);
    void finishStep(uint32_t step,double dt,bool complete,
        const World&,const HexapodSceneObjects&,const TerrainPatch&);
private:
    acquisition::BootId boot_;uint64_t generation_{1};bool active_{};
    acquisition::Query configuration_{};acquisition::Reply latest_{};
    uint64_t elapsed_{};double duration_{};uint16_t substeps_{};
    acquisition::Validity flow_validity_{acquisition::Validity::Valid};
    std::array<double,2> integral_{},gap_{};double min_depth_{},max_depth_{};
    void resetExposure();
    void range(acquisition::Reply&,const World&,const HexapodSceneObjects&,const TerrainPatch&)const;
};
} // namespace minphys3d::demo

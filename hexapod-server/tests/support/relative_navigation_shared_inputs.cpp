#include "relative_navigation_shared_inputs.hpp"

namespace test_local::relative_navigation {
bool projectSharedInputs(const SharedInputBatch& batch,SharedInputProjection& out){
    out={};auto reject=[&](const char* why){out.reason=why;return false;};const size_t count=batch.captures.size(),n=count*kInputSize,m=count*3;
    if(!batch.joint_input_model_declared||!batch.epoch||!batch.calibration_revision)return reject("shared_input_model_required");
    if(!count||count>8||batch.covariance.n!=n||batch.covariance.values.size()!=n*n)return reject("shared_input_dimension_bound");
    if(!detail::covariancePsd(batch.covariance,n))return reject("invalid_joint_input_covariance");
    for(size_t i=0;i<n;++i)if(batch.covariance[i][i]<0)return reject("invalid_joint_input_covariance");
    SharedInputProjection next;next.epoch=batch.epoch;next.calibration_revision=batch.calibration_revision;next.input_dimension=n;
    next.mean.resize(m);next.jacobian.resize(m*n);next.covariance=SharedSquare(m);double yaw=0;
    for(size_t i=0;i<count;++i){const auto& c=batch.captures[i];const auto& first=batch.captures.front();
        if(!c.flow_stream||!c.gyro_stream||!c.flow_sequence||!c.gyro_sequence||!c.end_us||c.flow_stream!=first.flow_stream||c.gyro_stream!=first.gyro_stream||
           !std::isfinite(c.propagation_s)||c.propagation_s<=0||c.propagation_s>.04||c.end_us<std::ceil(c.input.exposure_s*1e6))return reject("invalid_shared_acquisition");
        if(i){const auto& p=batch.captures[i-1];if(c.flow_sequence<=p.flow_sequence||c.gyro_sequence<=p.gyro_sequence||c.end_us<=p.end_us||
            std::abs(c.propagation_s-double(c.end_us-p.end_us)*1e-6)>1e-12)return reject("shared_acquisition_order_or_gap");}
        SensorProjection projection;std::string reason;if(!projectSensor(c.input,projection,reason)){out.reason=reason;return false;}
        next.mean[3*i]=projection.level_body_velocity[0];next.mean[3*i+1]=projection.level_body_velocity[1];yaw+=projection.yaw_rate*c.propagation_s;next.mean[3*i+2]=yaw;
        if(i)for(size_t j=0;j<9*i;++j)next.jacobian[(3*i+2)*n+j]=next.jacobian[(3*(i-1)+2)*n+j];
        for(size_t k=0;k<kInputSize;++k){next.jacobian[(3*i)*n+9*i+k]=projection.velocity_jacobian[0][k];
            next.jacobian[(3*i+1)*n+9*i+k]=projection.velocity_jacobian[1][k];
            next.jacobian[(3*i+2)*n+9*i+k]=c.propagation_s*projection.yaw_rate_jacobian[k];}
    }
    // L Sigma L' includes velocity/yaw and inter-exposure cross covariance.
    // No separate gyro R is added after reusing this same primitive error.
    std::vector<double> cross(m*n);
    for(size_t i=0;i<m;++i)for(size_t a=0;a<n;++a)for(size_t b=0;b<n;++b)cross[i*n+a]+=next.jacobian[i*n+b]*batch.covariance[b][a];
    for(size_t i=0;i<m;++i)for(size_t j=i;j<m;++j){double value=0;for(size_t k=0;k<n;++k)value+=cross[i*n+k]*next.jacobian[j*n+k];
        next.covariance[i][j]=next.covariance[j][i]=value;}
    if(!detail::covariancePsd(next.covariance,m))return reject("invalid_shared_projection_covariance");
    for(double value:next.mean)if(!std::isfinite(value))return reject("invalid_shared_projection_mean");
    next.computed=true;next.reason="test_only_linearized_shared_input_covariance";out=std::move(next);return true;
}
} // namespace test_local::relative_navigation

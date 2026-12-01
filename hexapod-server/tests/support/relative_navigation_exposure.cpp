#include "relative_navigation_exposure.hpp"
#include "relative_navigation_covariance.hpp"
#include <algorithm>
#include <cmath>
namespace test_local::relative_navigation {
namespace {
constexpr size_t d=9;
double dot(const Vec3& a,const Vec3& b){return a.x*b.x+a.y*b.y+a.z*b.z;}
Vec3 vector(const std::array<double,3>& a){return {a[0],a[1],a[2]};}
bool sameMount(const hexapod_bridge::flow::Mount& a,const hexapod_bridge::flow::Mount& b){
    return a.configured==b.configured&&a.position_m==b.position_m&&a.x==b.x&&a.y==b.y;
}
bool sameKnot(const ExposureKnot& a,const ExposureKnot& b){
    return a.stream==b.stream&&a.sequence==b.sequence&&a.acquisition_us==b.acquisition_us&&
        a.calibration_revision==b.calibration_revision&&a.roll==b.roll&&a.pitch==b.pitch&&a.height_m==b.height_m&&
        a.vertical_velocity_mps==b.vertical_velocity_mps&&a.known_world_acceleration.x==b.known_world_acceleration.x&&
        a.known_world_acceleration.y==b.known_world_acceleration.y&&a.known_world_acceleration.z==b.known_world_acceleration.z&&a.body_gyro.x==b.body_gyro.x&&
        a.body_gyro.y==b.body_gyro.y&&a.body_gyro.z==b.body_gyro.z&&sameMount(a.mount,b.mount)&&a.acquisition_qualified==b.acquisition_qualified;
}
bool sameExposure(const FlowExposure& a,const FlowExposure& b){
    return a.stream==b.stream&&a.sequence==b.sequence&&a.start_us==b.start_us&&a.end_us==b.end_us&&
        a.calibration_revision==b.calibration_revision&&a.mean_rate==b.mean_rate&&a.camera_noise==b.camera_noise&&
        a.interval_qualified==b.interval_qualified&&a.independent_camera_noise==b.independent_camera_noise;
}
std::array<double,3> yawMap(double roll,double pitch){return {0,std::sin(roll)/std::cos(pitch),std::cos(roll)/std::cos(pitch)};}
double rate(const Vec3& omega,double roll,double pitch){const auto l=yawMap(roll,pitch);return l[1]*omega.y+l[2]*omega.z;}
}
ExposureParameterCovariance ExposureFilter::parameterPrior()const{
    ExposureParameterCovariance p{};
    for(size_t i=0;i<kCalibrationSize;++i){
        for(size_t j=0;j<kCalibrationSize;++j)p[i][j]=settings_.prior.calibration_covariance[i][j];
        for(size_t j=0;j<kFlowErrorSize;++j)p[i][kCalibrationSize+j]=p[kCalibrationSize+j][i]=settings_.geometry_flow_cross[i][j];
    }
    for(size_t i=0;i<kFlowErrorSize;++i)for(size_t j=0;j<kFlowErrorSize;++j)
        p[kCalibrationSize+i][kCalibrationSize+j]=settings_.flow_error_covariance[i][j];
    return p;
}
bool ExposureFilter::validSettings()const{
    const auto& p=settings_.prior;
    if(!settings_.gyro_error_model_qualified)return false;
    for(double value:{p.acceleration_density,p.gyro_density,p.bias_walk_density,p.initial_velocity_std,p.initial_bias_std,
                      settings_.gyro_error_std,settings_.gyro_correlation_s})
        if(!std::isfinite(value)||value<0||value>1)return false;
    if(p.initial_velocity_std<=0||settings_.gyro_error_std>.1||settings_.maximum_knots<4||settings_.maximum_knots>64||
       settings_.history_us<40000||settings_.history_us>200000||!detail::covariancePsd(p.calibration_covariance,kCalibrationSize))return false;
    for(size_t k=0;k<kCalibrationSize;++k)
        if(p.calibration_covariance[k][k]<0||p.calibration_covariance[k][k]>.01||(p.calibration_covariance[k][k]>0&&!p.calibration_revision))return false;
    const auto joint=parameterPrior();
    if(!detail::covariancePsd(joint,kExposureParameterSize))return false;
    bool have_flow_prior=false;
    for(size_t i=kCalibrationSize;i<kExposureParameterSize;++i){
        if(joint[i][i]<0||joint[i][i]>.1*.1)return false; // Declared test-domain std <= 0.1.
        for(size_t j=0;j<kExposureParameterSize;++j)have_flow_prior=have_flow_prior||joint[i][j]!=0;
    }
    if(have_flow_prior&&(!settings_.flow_error_model_qualified||!p.calibration_revision))return false;
    if(settings_.exact_known_geometry_products){
        if(settings_.maximum_knots>12||!p.calibration_revision||!settings_.flow_error_model_qualified||
           p.initial_bias_std!=0||p.gyro_density!=0||p.bias_walk_density!=0||settings_.gyro_error_std!=0)return false;
        for(const auto& row:p.calibration_covariance)for(double value:row)if(value!=0)return false;
        for(const auto& row:settings_.geometry_flow_cross)for(double value:row)if(value!=0)return false;
    }
    return true;
}
bool ExposureFilter::validKnot(const ExposureKnot& k)const{
    if(!k.stream||!k.sequence||!k.acquisition_us||!k.acquisition_qualified||
       k.calibration_revision!=settings_.prior.calibration_revision||!k.mount.configured||!hexapod_bridge::flow::valid_mount(k.mount))return false;
    for(double v:{k.roll,k.pitch,k.height_m,k.vertical_velocity_mps,k.body_gyro.x,k.body_gyro.y,k.body_gyro.z})if(!std::isfinite(v))return false;
    if(!std::isfinite(vecNorm(k.known_world_acceleration))||k.known_world_acceleration.z!=0||
       vecNorm(k.known_world_acceleration)>1||(!settings_.exact_known_geometry_products&&vecNorm(k.known_world_acceleration)!=0))return false;
    return std::abs(k.roll)<=.3&&std::abs(k.pitch)<=.3&&k.height_m>=.08&&k.height_m<=6&&
        std::abs(k.vertical_velocity_mps)<=.5&&vecNorm(k.body_gyro)<=.5;
}
bool ExposureFilter::start(const ExposureKnot& k){
    if(epoch_){diagnostics_.reason="independent_epoch_prior_required";return false;}
    EpochPrior prior;
    const auto& p=settings_.prior;
    prior.covariance[2][2]=prior.covariance[3][3]=p.initial_velocity_std*p.initial_velocity_std;
    prior.covariance[5][5]=p.initial_bias_std*p.initial_bias_std;
    for(size_t i=6;i<d;++i)prior.covariance[i][i]=settings_.gyro_error_std*settings_.gyro_error_std;
    return initialize(k,prior);
}
bool ExposureFilter::initialize(const ExposureKnot& k,const EpochPrior& prior){
    if(!validSettings()||!validKnot(k)){diagnostics_.reason="invalid_initialization";return false;}
    std::vector<Clone> initial(1);initial[0].input=k;std::copy(prior.mean.begin(),prior.mean.end(),initial[0].x.begin());
    const size_t width=stride();Square covariance(width+kExposureParameterSize);
    for(size_t i=0;i<d;++i){
        if(!std::isfinite(prior.covariance[i][i])||prior.covariance[i][i]>1){diagnostics_.reason="invalid_epoch_prior";return false;}
        for(size_t j=0;j<d;++j)covariance[i][j]=prior.covariance[i][j];
        for(size_t j=0;j<kCalibrationSize;++j)covariance[i][width+j]=covariance[width+j][i]=prior.calibration_cross[i][j];
        for(size_t j=0;j<kFlowErrorSize;++j)covariance[i][width+kCalibrationSize+j]=covariance[width+kCalibrationSize+j][i]=prior.flow_error_cross[i][j];
    }
    // Relative origin is a definition, not zero uncertainty about an old pose.
    for(size_t i:{size_t{0},size_t{1},size_t{4}}){
        if(prior.mean[i]!=0){diagnostics_.reason="nonrelative_epoch_origin";return false;}
        for(size_t j=0;j<covariance.n;++j)
            if(covariance[i][j]!=0||covariance[j][i]!=0){diagnostics_.reason="nonrelative_epoch_origin";return false;}
    }
    const auto parameters=parameterPrior();
    for(size_t i=0;i<kExposureParameterSize;++i)for(size_t j=0;j<kExposureParameterSize;++j)
        covariance[width+i][width+j]=parameters[i][j];
    if(!safe(initial)||!detail::covariancePsd(covariance,covariance.n)){diagnostics_.reason="invalid_epoch_prior";return false;}
    if(settings_.exact_known_geometry_products){
        if(!initializeProducts(prior)){diagnostics_.reason="unsupported_product_prior";return false;}
        for(size_t i=0;i<covariance.n;++i)for(size_t j=0;j<covariance.n;++j)covariance[i][j]=product_moments_.covariance(i,j);
    }
    clones_=std::move(initial);covariance_=std::move(covariance);diagnostics_={};
    flow_stream_=retired_sequence_=0;consumed_.clear();++epoch_;valid_=true;
    last_flow_acquisition_us_=last_flow_sequence_=0;
    replay_factors_.clear();replay_anchor_=ReplayState();
    if(chronologicalReplay()){
        replay_anchor_=replayState();diagnostics_.chronological_replay=true;
        diagnostics_.anchor_knots=diagnostics_.peak_replay_knots=1;
    }
    diagnostics_.reason="relative_epoch_started";diagnostics_.knots=1;diagnostics_.covariance_dimension=covariance_.n;return true;
}
bool ExposureFilter::initializeProducts(const EpochPrior& prior){
    for(const auto& row:prior.calibration_cross)for(double x:row)if(x!=0)return false;
    for(const auto& row:prior.flow_error_cross)for(double x:row)if(x!=0)return false;
    for(size_t i=4;i<d;++i){if(prior.mean[i]!=0)return false;
        for(size_t j=0;j<d;++j)if(prior.covariance[i][j]!=0||prior.covariance[j][i]!=0)return false;}
    // Gain primitives first, followed by independent residual bias primitives.
    constexpr std::array<size_t,4> order{2,3,0,1};
    std::array<std::array<double,4>,4> lower{};
    for(size_t i=0;i<4;++i)for(size_t j=0;j<=i;++j){double value=settings_.flow_error_covariance[order[i]][order[j]];
        for(size_t u=0;u<j;++u)value-=lower[i][u]*lower[j][u];
        if(!std::isfinite(value))return false;
        if(i==j){if(value<0)return false;lower[i][j]=std::sqrt(value);}
        else if(lower[j][j]!=0)lower[i][j]=value/lower[j][j];
        else if(value!=0)return false;
        if(!std::isfinite(lower[i][j]))return false;
    }
    product_bounds::ProductMoments next(stride()+kExposureParameterSize);
    const auto index=[&](size_t i){return stride()+kCalibrationSize+order[i];};
    for(size_t i=0;i<4;++i){next.mean[index(i)]={lower[i][0],lower[i][1]};
        for(size_t j=0;j<4;++j)next.at(0,index(i),0,index(j))=lower[i][2]*lower[j][2]+lower[i][3]*lower[j][3];}
    for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){next.at(0,i,0,j)=prior.covariance[i][j];
        for(size_t a=0;a<2;++a)for(size_t z=0;z<2;++z){
            next.symmetric(0,i,1+z,d+4*a+j,lower[a][z]*prior.covariance[i][j]);
            for(size_t b=0;b<2;++b)for(size_t t=0;t<2;++t)
                next.at(1+z,d+4*a+i,1+t,d+4*b+j)=lower[a][z]*lower[b][t]*prior.covariance[i][j];
        }
    }
    for(size_t a=0;a<2;++a)for(size_t z=0;z<2;++z)for(size_t i=0;i<4;++i)next.mean[d+4*a+i][z]=lower[a][z]*prior.mean[i];
    product_moments_=std::move(next);
    for(size_t a=0;a<2;++a)for(size_t z=0;z<2;++z)gain_loading_[a][z]=lower[a][z];
    return true;
}
bool ExposureFilter::reacquire(const ExposureKnot& k,const EpochPrior& prior,uint64_t host_now){
    if(!epoch_||prior.source!=EpochPriorSource::IndependentSyntheticOracle||!prior.evidence_id||
       prior.evidence_id<=last_prior_evidence_id_||prior.acquisition_us!=k.acquisition_us||
       prior.gyro_stream!=k.stream||prior.gyro_sequence!=k.sequence||prior.calibration_revision!=k.calibration_revision||
       k.acquisition_us<=clones_.back().input.acquisition_us||host_now<k.acquisition_us||host_now-k.acquisition_us>50000){
        diagnostics_.reason="independent_epoch_prior_required";return false;
    }
    // Validate completely before replacing the previous diagnostic trajectory.
    if(!initialize(k,prior))return false;
    last_prior_evidence_id_=prior.evidence_id;diagnostics_.reason="independent_relative_epoch_started";return true;
}
bool ExposureFilter::safe(const std::vector<Clone>& nodes)const{
    for(const auto& node:nodes){
        for(double v:node.x)if(!std::isfinite(v))return false;
        if(std::hypot(node.x[2],node.x[3])>.5||std::abs(node.x[5])>.5||
           std::hypot(node.x[6],std::hypot(node.x[7],node.x[8]))>.5)return false;
    }
    return true;
}
bool ExposureFilter::predict(const ExposureKnot& k){
    if(!valid_){diagnostics_.reason="epoch_required";return false;}
    const auto& previous=clones_.back();
    if(k.stream!=previous.input.stream||k.calibration_revision!=previous.input.calibration_revision||!sameMount(k.mount,previous.input.mount)){
        valid_=false;diagnostics_.reason="source_or_calibration_changed";return false;
    }
    if(sameKnot(k,previous.input)){diagnostics_.reason="duplicate_gyro";return true;}
    if(!validKnot(k)||k.sequence<=previous.input.sequence||k.acquisition_us<=previous.input.acquisition_us||
       k.acquisition_us-previous.input.acquisition_us>50000){
        valid_=false;diagnostics_.reason="invalid_gyro_or_gap";return false;
    }
    const double dt=(k.acquisition_us-previous.input.acquisition_us)*1e-6;
    const double rho=settings_.gyro_correlation_s>0?std::exp(-dt/settings_.gyro_correlation_s):0;
    const double roll=.5*(k.roll+previous.input.roll),pitch=.5*(k.pitch+previous.input.pitch);
    const auto l=yawMap(roll,pitch);
    Clone next{k,previous.x};next.x[0]+=next.x[2]*dt;next.x[1]+=next.x[3]*dt;
    std::array<double,4> known_input{};
    if(settings_.exact_known_geometry_products){known_input={.5*dt*dt*k.known_world_acceleration.x,.5*dt*dt*k.known_world_acceleration.y,
        dt*k.known_world_acceleration.x,dt*k.known_world_acceleration.y};
        for(size_t i=0;i<4;++i)next.x[i]+=known_input[i];}
    for(size_t i=6;i<d;++i)next.x[i]*=rho;
    const Vec3 corrected=k.body_gyro-Vec3{next.x[6],next.x[7],next.x[8]};
    next.x[4]=principalAngleRad(next.x[4]+dt*(rate(corrected,roll,pitch)-next.x[5]));
    const size_t width=stride();std::array<std::array<double,17>,17> f{},q{};
    for(size_t i=0;i<width;++i)f[i][i]=1;
    f[0][2]=f[1][3]=dt;f[4][5]=-dt;
    for(size_t i=0;i<3;++i){f[6+i][6+i]=rho;f[4][6+i]=-dt*l[i]*rho;}
    const double a=settings_.prior.acceleration_density*settings_.prior.acceleration_density;
    for(size_t i=0;i<2;++i){q[i][i]=a*dt*dt*dt/3;q[i][i+2]=q[i+2][i]=a*dt*dt/2;q[i+2][i+2]=a*dt;}
    const double b=settings_.prior.bias_walk_density*settings_.prior.bias_walk_density;
    q[5][5]=b*dt;q[4][5]=q[5][4]=-b*dt*dt/2;
    q[4][4]=b*dt*dt*dt/3+settings_.prior.gyro_density*settings_.prior.gyro_density*dt;
    const double innovation=settings_.gyro_error_std*settings_.gyro_error_std*(1-rho*rho);
    for(size_t i=0;i<3;++i){q[6+i][6+i]=innovation;q[4][6+i]=q[6+i][4]=-dt*l[i]*innovation;q[4][4]+=dt*dt*l[i]*l[i]*innovation;}
    std::array<ExposureParameterVector,17> g{};
    g[4][7]=-dt*(std::cos(roll)*corrected.y-std::sin(roll)*corrected.z)/std::cos(pitch);
    g[4][8]=-dt*rate(corrected,roll,pitch)*std::tan(pitch);
    if(settings_.exact_known_geometry_products)for(size_t axis=0;axis<2;++axis){
        f[d+4*axis][d+4*axis+2]=f[d+4*axis+1][d+4*axis+3]=dt;
        for(size_t i=0;i<4;++i)g[d+4*axis+i][kCalibrationSize+2+axis]=known_input[i];}
    const size_t old_active=width*clones_.size(),last=old_active-width,old_n=covariance_.n;
    Square expanded(old_n+width);
    const auto remap=[&](size_t i){return i<old_active?i:i+width;};
    for(size_t i=0;i<old_n;++i)for(size_t j=0;j<old_n;++j)expanded[remap(i)][remap(j)]=covariance_[i][j];
    for(size_t i=0;i<width;++i)for(size_t j=0;j<old_n;++j){
        double value=0;
        for(size_t u=0;u<width;++u)value+=f[i][u]*covariance_[last+u][j];
        for(size_t u=0;u<kExposureParameterSize;++u)value+=g[i][u]*covariance_[old_active+u][j];
        expanded[old_active+i][remap(j)]=expanded[remap(j)][old_active+i]=value;
    }
    for(size_t i=0;i<width;++i)for(size_t j=0;j<width;++j){
        double value=q[i][j];
        for(size_t u=0;u<width;++u)value+=expanded[old_active+i][last+u]*f[j][u];
        for(size_t u=0;u<kExposureParameterSize;++u)value+=expanded[old_active+i][old_active+width+u]*g[j][u];
        expanded[old_active+i][old_active+j]=value;
    }
    auto trial=clones_;trial.push_back(next);
    if(!safe(trial)){valid_=false;diagnostics_.reason="unsafe_prediction";return false;}
    if(settings_.exact_known_geometry_products){
        product_bounds::ProductMoments::Rows rows(width);product_bounds::ProductMoments noise(width);
        for(size_t i=0;i<width;++i){
            for(size_t j=0;j<width;++j)if(f[i][j]!=0)rows[i].push_back({last+j,f[i][j]});
            for(size_t j=0;j<kExposureParameterSize;++j)if(g[i][j]!=0)rows[i].push_back({old_active+j,g[i][j]});}
        for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j){noise.at(0,i,0,j)=q[i][j];
            for(size_t axis=0;axis<2;++axis)for(size_t z=0;z<2;++z){
                noise.symmetric(0,i,1+z,d+4*axis+j,gain_loading_[axis][z]*q[i][j]);
                for(size_t other=0;other<2;++other)for(size_t t=0;t<2;++t)
                    noise.at(1+z,d+4*axis+i,1+t,d+4*other+j)=gain_loading_[axis][z]*gain_loading_[other][t]*q[i][j];}}
        product_moments_=product_moments_.append(old_active,rows,noise);
        for(size_t i=0;i<expanded.n;++i)for(size_t j=0;j<expanded.n;++j)expanded[i][j]=product_moments_.covariance(i,j);
    }
    for(size_t i=0;i<expanded.n;++i)for(size_t j=i;j<expanded.n;++j){
        const double value=.5*(expanded[i][j]+expanded[j][i]);
        if(!std::isfinite(value)){valid_=false;diagnostics_.reason="nonfinite_prediction_covariance";return false;}
        expanded[i][j]=expanded[j][i]=value;
    }
    clones_=std::move(trial);covariance_=std::move(expanded);
    while(!replay_worker_&&(clones_.size()>settings_.maximum_knots||(clones_.size()>2&&k.acquisition_us-clones_[1].input.acquisition_us>settings_.history_us)))
        marginalizeOldest();
    if(chronologicalReplay()&&!replay_worker_&&!replayAccepted(nullptr,&k)){valid_=false;return false;}
    diagnostics_.reason="predicted_correlated_gyro";diagnostics_.knots=clones_.size();diagnostics_.covariance_dimension=covariance_.n;return true;
}
void ExposureFilter::marginalizeOldest(){
    const size_t width=stride();Square remaining(covariance_.n-width);
    for(size_t i=0;i<remaining.n;++i)for(size_t j=0;j<remaining.n;++j)remaining[i][j]=covariance_[i+width][j+width];
    if(settings_.exact_known_geometry_products)product_moments_.removeFirst(width);
    covariance_=std::move(remaining);clones_.erase(clones_.begin());
    consumed_.erase(std::remove_if(consumed_.begin(),consumed_.end(),[&](const auto& e){
        if(e.end_us<clones_.front().input.acquisition_us){retired_sequence_=std::max(retired_sequence_,e.sequence);return true;}return false;
    }),consumed_.end());
}
bool ExposureFilter::imageSlice(const ExposureKnot& a,const ExposureKnot& b,
        const Motion& xa,const Motion& xb,const CalibrationVector& calibration,std::array<double,2>& result){
    if(b.acquisition_us<=a.acquisition_us)return false;
    const double dt=(b.acquisition_us-a.acquisition_us)*1e-6;
    const double roll=.5*(a.roll+b.roll)-calibration[7],pitch=.5*(a.pitch+b.pitch)-calibration[8];
    const double yaw=xa[4]+.5*shortestAngleDeltaRad(xa[4],xb[4]);
    auto mount=b.mount;for(size_t i=0;i<3;++i)mount.position_m[i]-=calibration[i+1];
    const auto rm=Mat3::rotZ(-calibration[6])*Mat3::rotY(-calibration[5])*Mat3::rotX(-calibration[4]);
    const auto x=rm*vector(mount.x),y=rm*vector(mount.y),beam=cross(x,y);
    const auto r=Mat3::rotZ(yaw)*Mat3::rotY(pitch)*Mat3::rotX(roll);
    const auto world_beam=r*beam;
    const double height=.5*(a.height_m+b.height_m)-calibration[0];
    const double range=(height+(r*vector(mount.position_m)).z)/(-world_beam.z);
    if(world_beam.z>-std::cos(.35)||range<.08||range>6)return false;
    const auto yaw_axis=eulerRatesToBodyAngularRate({roll,pitch,0},{0,0,1}).raw();
    const auto omega=b.body_gyro-Vec3{xb[6],xb[7],xb[8]}-yaw_axis*(.5*(xa[5]+xb[5]));
    const Vec3 average_world_velocity{(xb[0]-xa[0])/dt,(xb[1]-xa[1])/dt,.5*(a.vertical_velocity_mps+b.vertical_velocity_mps)};
    const auto sensor=r.transpose()*average_world_velocity+cross(omega,vector(mount.position_m))+cross(omega,beam)*range;
    result={dot(sensor,x)/range,dot(sensor,y)/range};
    return std::isfinite(result[0])&&std::isfinite(result[1]);
}
bool ExposureFilter::meanImage(const std::vector<Clone>& nodes,size_t begin,size_t end,
        const ExposureParameterVector& calibration,std::array<double,2>& result)const{
    result={};const double span=nodes[end].input.acquisition_us-nodes[begin].input.acquisition_us;
    CalibrationVector geometry{};std::copy_n(calibration.begin(),kCalibrationSize,geometry.begin());
    for(size_t i=begin+1;i<=end;++i){
        std::array<double,2> value{};
        Motion first{},last{};std::copy_n(nodes[i-1].x.begin(),d,first.begin());std::copy_n(nodes[i].x.begin(),d,last.begin());
        if(!imageSlice(nodes[i-1].input,nodes[i].input,first,last,geometry,value))return false;
        const double weight=(nodes[i].input.acquisition_us-nodes[i-1].input.acquisition_us)/span;
        for(size_t j=0;j<2;++j)result[j]+=weight*((1-calibration[kCalibrationSize+2+j])*value[j]-calibration[kCalibrationSize+j]);
    }
    return true;
}
bool ExposureFilter::productJacobian(size_t begin,size_t end,std::vector<std::array<double,2>>& h)const{
    const size_t width=stride(),active=width*clones_.size();
    const double span=(clones_[end].input.acquisition_us-clones_[begin].input.acquisition_us)*1e-6;
    CalibrationVector zero{};
    for(size_t i=begin+1;i<=end;++i){
        const auto& a=clones_[i-1];const auto& b=clones_[i];
        const double dt=(b.input.acquisition_us-a.input.acquisition_us)*1e-6,weight=dt/span;
        Motion first{},last{};first[4]=a.x[4];last[4]=b.x[4];std::array<double,2> offset{};
        if(!imageSlice(a.input,b.input,first,last,zero,offset))return false;
        for(size_t axis=0;axis<2;++axis){h[active+kCalibrationSize+axis][axis]=-1;
            h[active+kCalibrationSize+2+axis][axis]-=weight*offset[axis];}
        for(size_t j=0;j<2;++j){last[j]=dt;std::array<double,2> value{};
            if(!imageSlice(a.input,b.input,first,last,zero,value))return false;
            last[j]=0;
            for(size_t axis=0;axis<2;++axis){const double coefficient=weight*(value[axis]-offset[axis])/dt;
                h[i*width+j][axis]+=coefficient;h[(i-1)*width+j][axis]-=coefficient;
                h[i*width+d+4*axis+j][axis]-=coefficient;h[(i-1)*width+d+4*axis+j][axis]+=coefficient;}
        }
    }
    return true;
}
bool ExposureFilter::update(const FlowExposure& packet,uint64_t host_now){
    auto reject=[&](const char* reason){diagnostics_.reason=reason;return false;};
    if(!valid_)return reject("epoch_required");
    if(!host_now)host_now=clones_.back().input.acquisition_us;
    if(host_now<clones_.back().input.acquisition_us||host_now-clones_.back().input.acquisition_us>50000)return reject("gyro_history_stale");
    if(packet.calibration_revision!=settings_.prior.calibration_revision||(flow_stream_&&packet.stream!=flow_stream_)){
        valid_=false;return reject("source_or_calibration_changed");
    }
    if(!packet.interval_qualified||!packet.independent_camera_noise)return reject("exposure_or_camera_noise_unqualified");
    if(!packet.stream||!packet.sequence||packet.start_us>=packet.end_us||packet.end_us-packet.start_us>40000||
       packet.arrival_us<packet.end_us||packet.arrival_us>host_now||
       !std::isfinite(packet.mean_rate[0])||!std::isfinite(packet.mean_rate[1])||
       packet.camera_noise[0][0]<=0||packet.camera_noise[1][1]<=0||!detail::covariancePsd(packet.camera_noise,2))return reject("invalid_exposure");
    if(packet.sequence<=retired_sequence_||packet.start_us<clones_.front().input.acquisition_us)return reject("expired_exposure");
    if(packet.end_us>clones_.back().input.acquisition_us)return reject("awaiting_gyro_history");
    if(host_now-packet.end_us>settings_.history_us)return reject("expired_exposure");
    for(const auto& e:consumed_){
        if(e.sequence==packet.sequence){if(!sameExposure(e,packet)){valid_=false;return reject("reused_exposure_identity");}diagnostics_.reason="duplicate_exposure";return true;}
        if((e.sequence<packet.sequence)!=(e.end_us<packet.end_us)){valid_=false;return reject("sequence_time_mismatch");}
    }
    if(consumed_.size()>=128)return reject("exposure_history_bound");
    const auto find=[&](uint64_t time){return std::find_if(clones_.begin(),clones_.end(),[&](const auto& node){return node.input.acquisition_us==time;});};
    const auto first=find(packet.start_us),last=find(packet.end_us);
    if(first==clones_.end()||last==clones_.end())return reject("unsupported_acquisition_grid");
    if(chronologicalReplay()&&!replay_worker_)return replayAccepted(&packet,nullptr);
    return applyExposure(packet);
}
bool ExposureFilter::applyExposure(const FlowExposure& packet){
    auto reject=[&](const char* reason){diagnostics_.reason=reason;return false;};
    const auto find=[&](uint64_t time){return std::find_if(clones_.begin(),clones_.end(),[&](const auto& node){return node.input.acquisition_us==time;});};
    const auto first=find(packet.start_us),last=find(packet.end_us);
    if(first==clones_.end()||last==clones_.end())return reject("unsupported_replay_grid");
    const size_t width=stride(),begin=size_t(first-clones_.begin()),end=size_t(last-clones_.begin()),active=width*clones_.size(),n=covariance_.n;
    ExposureParameterVector zero{};std::array<double,2> predicted{};
    if(!meanImage(clones_,begin,end,zero,predicted))return reject("unsafe_projection");
    std::vector<std::array<double,2>> h(n),ph(n),gain(n);
    constexpr double epsilon=1e-6;
    auto model=clones_;
    if(settings_.exact_known_geometry_products){if(!productJacobian(begin,end,h))return reject("unsafe_product_projection");}
    else {
    for(size_t k=begin;k<=end;++k)for(size_t j=0;j<d;++j){
        const double original=model[k].x[j];std::array<double,2> lo{},hi{};
        model[k].x[j]=original-epsilon;if(!meanImage(model,begin,end,zero,lo))return reject("unsafe_linearization");
        model[k].x[j]=original+epsilon;if(!meanImage(model,begin,end,zero,hi))return reject("unsafe_linearization");
        model[k].x[j]=original;
        for(size_t axis=0;axis<2;++axis)h[k*d+j][axis]=(hi[axis]-lo[axis])/(2*epsilon);
    }
    for(size_t k=0;k<kExposureParameterSize;++k){
        auto lc=zero,hc=zero;lc[k]=-epsilon;hc[k]=epsilon;std::array<double,2> lo{},hi{};
        if(!meanImage(clones_,begin,end,lc,lo)||!meanImage(clones_,begin,end,hc,hi))return reject("unsafe_parameter_linearization");
        for(size_t axis=0;axis<2;++axis)h[active+k][axis]=(hi[axis]-lo[axis])/(2*epsilon);
    }
    }
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t axis=0;axis<2;++axis)ph[i][axis]+=covariance_[i][j]*h[j][axis];
    auto innovation=packet.camera_noise;
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<n;++k)innovation[i][j]+=h[k][i]*ph[k][j];
    const auto& s=innovation;const double determinant=s[0][0]*s[1][1]-s[0][1]*s[1][0];
    if(!std::isfinite(determinant)||determinant<=1e-18||!detail::covariancePsd(s,2))return reject("invalid_innovation_covariance");
    const std::array<double,2> residual{packet.mean_rate[0]-predicted[0],packet.mean_rate[1]-predicted[1]};
    diagnostics_.nis=(s[1][1]*residual[0]*residual[0]-(s[0][1]+s[1][0])*residual[0]*residual[1]+s[0][0]*residual[1]*residual[1])/determinant;
    if(!std::isfinite(diagnostics_.nis))return reject("invalid_innovation");
    if(!settings_.gaussian_consistency_oracle&&diagnostics_.nis>9.21){
        consumed_.push_back(packet);flow_stream_=packet.stream;++diagnostics_.innovation_rejected;
        if(diagnostics_.confidence_usable)diagnostics_.quarantine_reason="innovation_rejected";
        diagnostics_.confidence_usable=false;return reject("innovation_rejected");
    }
    for(size_t k=0;k<active;++k){
        if(settings_.exact_known_geometry_products&&k%width>=d)continue;
        gain[k][0]=(ph[k][0]*s[1][1]-ph[k][1]*s[1][0])/determinant;
        gain[k][1]=(-ph[k][0]*s[0][1]+ph[k][1]*s[0][0])/determinant;
    } // Parameter gain stays identically zero.
    auto candidate=clones_;Square posterior=covariance_;
    for(size_t k=0;k<active;++k)candidate[k/width].x[k%width]+=gain[k][0]*residual[0]+gain[k][1]*residual[1];
    for(auto& node:candidate)node.x[4]=principalAngleRad(node.x[4]);
    for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){
        double value=covariance_[i][j];
        for(size_t u=0;u<2;++u){value-=gain[i][u]*ph[j][u]+ph[i][u]*gain[j][u];
            for(size_t v=0;v<2;++v)value+=gain[i][u]*s[u][v]*gain[j][v];}
        posterior[i][j]=posterior[j][i]=value;
    }
    auto moments=product_moments_;
    if(settings_.exact_known_geometry_products){moments.update(gain,h,packet.camera_noise);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)posterior[i][j]=moments.covariance(i,j);}
    if(!safe(candidate)||!detail::covariancePsd(posterior,n)){
        consumed_.push_back(packet);flow_stream_=packet.stream;
        if(diagnostics_.confidence_usable)diagnostics_.quarantine_reason="unsafe_candidate";
        diagnostics_.confidence_usable=false;return reject("unsafe_candidate");
    }
    clones_=std::move(candidate);covariance_=std::move(posterior);consumed_.push_back(packet);flow_stream_=packet.stream;
    if(settings_.exact_known_geometry_products)product_moments_=std::move(moments);
    if(packet.end_us>last_flow_acquisition_us_)last_flow_sequence_=packet.sequence;
    last_flow_acquisition_us_=std::max(last_flow_acquisition_us_,packet.end_us);
    ++diagnostics_.accepted;diagnostics_.reason="accepted_exposure";return true;
}
ExposureFilter::ReplayState ExposureFilter::replayState()const{return {clones_,covariance_,product_moments_};}
void ExposureFilter::restoreReplayState(const ReplayState& state){
    clones_=state.clones;covariance_=state.covariance;product_moments_=state.moments;
}
bool ExposureFilter::replayAccepted(const FlowExposure* packet,const ExposureKnot* prediction){
    // Admission/identity/freshness checks are done once, by update(). Internal
    // replay is numerical reconstruction, not a new receipt or authority event.
    ExposureFilter worker(settings_);worker.replay_worker_=true;worker.valid_=true;
    worker.gain_loading_=gain_loading_;worker.restoreReplayState(replay_anchor_);
    auto factors=replay_factors_;if(packet)factors.push_back(*packet);
    std::sort(factors.begin(),factors.end(),[](const auto& a,const auto& b){return a.end_us<b.end_us;});
    const auto fail=[&](const char* reason){
        if(packet){consumed_.push_back(*packet);flow_stream_=packet->stream;}
        if(diagnostics_.confidence_usable)diagnostics_.quarantine_reason=reason;
        diagnostics_.confidence_usable=false;diagnostics_.reason=reason;return false;
    };
    if(factors.size()>128)return fail("replay_factor_bound");
    if(prediction&&!worker.predict(*prediction))return fail("replay_prediction_failed");
    // An interval was admitted wholly inside a <= K-knot live window. Retain
    // its older endpoints while its end is still live: <= 2K knots, plus one
    // temporary appended knot. Fail closed if this explicit bound is violated.
    const size_t peak=worker.clones_.size();
    if(peak>2*settings_.maximum_knots+1)return fail("replay_anchor_bound");
    const uint64_t cutoff=clones_.front().input.acquisition_us;
    size_t folded=0;
    if(prediction){
        while(folded<factors.size()&&factors[folded].end_us<cutoff){
            if(!worker.applyExposure(factors[folded]))return fail("replay_prefix_failed");
            ++folded;
        }
        factors.erase(factors.begin(),factors.begin()+folded);
        uint64_t first_needed=cutoff;for(const auto& factor:factors)first_needed=std::min(first_needed,factor.start_us);
        while(worker.clones_.size()>1&&worker.clones_.front().input.acquisition_us<first_needed)worker.marginalizeOldest();
    }
    auto anchor=worker.replayState();
    for(const auto& factor:factors)if(!worker.applyExposure(factor))return fail("chronological_replay_failed");
    while(worker.clones_.size()>1&&worker.clones_.front().input.acquisition_us<cutoff)worker.marginalizeOldest();
    // Commit only a completely rebuilt candidate. Bookkeeping is deliberately
    // not restored from the worker: duplicate receipts/rejections stay sticky.
    clones_=std::move(worker.clones_);covariance_=std::move(worker.covariance_);product_moments_=std::move(worker.product_moments_);
    replay_anchor_=std::move(anchor);replay_factors_=std::move(factors);
    if(packet){
        consumed_.push_back(*packet);flow_stream_=packet->stream;++diagnostics_.accepted;
        if(packet->end_us>last_flow_acquisition_us_)last_flow_sequence_=packet->sequence;
        last_flow_acquisition_us_=std::max(last_flow_acquisition_us_,packet->end_us);
    }
    if(folded||!replay_factors_.empty())diagnostics_.nis=worker.diagnostics_.nis;
    diagnostics_.reason=packet?"accepted_exposure":"predicted_correlated_gyro";
    ++diagnostics_.replay_passes;diagnostics_.replayed_factors+=folded+replay_factors_.size();diagnostics_.folded_factors+=folded;
    diagnostics_.pending_factors=replay_factors_.size();diagnostics_.anchor_knots=replay_anchor_.clones.size();
    diagnostics_.peak_replay_knots=std::max(diagnostics_.peak_replay_knots,peak);
    diagnostics_.knots=clones_.size();diagnostics_.covariance_dimension=covariance_.n;return true;
}
State ExposureFilter::state(uint64_t host_now)const{
    if(!host_now&&!clones_.empty())host_now=clones_.back().input.acquisition_us;
    State out;out.valid=!clones_.empty()&&health(host_now).eligible;
    out.epoch=epoch_;out.accepted_updates=diagnostics_.accepted;out.last_nis=diagnostics_.nis;
    if(clones_.empty())return out;
    const size_t width=stride(),last=width*(clones_.size()-1),active=width*clones_.size();
    for(size_t i=0;i<6;++i){out.x[i]=clones_.back().x[i];for(size_t j=0;j<6;++j)out.covariance[i][j]=covariance_[last+i][last+j];}
    out.acquisition_us=clones_.back().input.acquisition_us;out.calibration_revision=settings_.prior.calibration_revision;
    for(size_t i=0;i<kCalibrationSize;++i)for(size_t j=0;j<kCalibrationSize;++j)out.calibration_covariance[i][j]=covariance_[active+i][active+j];
    for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j)out.calibration_cross[i][j]=covariance_[last+i][active+j];
    return out;
}
ExposureParameters ExposureFilter::parameters()const{
    ExposureParameters out;out.calibration_revision=settings_.prior.calibration_revision;
    if(clones_.empty())return out;
    const size_t width=stride(),active=width*clones_.size(),last=active-width;
    for(size_t i=0;i<kExposureParameterSize;++i){
        for(size_t j=0;j<kExposureParameterSize;++j)out.covariance[i][j]=covariance_[active+i][active+j];
        for(size_t j=0;j<6;++j)out.motion_cross[j][i]=covariance_[last+j][active+i];
    }
    return out;
}
ExposureHealth ExposureFilter::health(uint64_t now)const{
    ExposureHealth out;out.model_valid=valid_;out.confidence_usable=valid_&&diagnostics_.confidence_usable;
    out.last_flow_acquisition_us=last_flow_acquisition_us_;
    if(!valid_||clones_.empty())return out;
    const auto gyro_time=clones_.back().input.acquisition_us;
    if(now<gyro_time){out.reason="host_time_reversed";return out;}
    out.gyro_age_us=now-gyro_time;out.gyro_fresh=out.gyro_age_us<=50000;
    out.flow_age_us=last_flow_acquisition_us_?now-last_flow_acquisition_us_:0;
    out.flow_fresh=last_flow_acquisition_us_&&out.flow_age_us<=50000;
    if(!diagnostics_.confidence_usable){out.reason="quarantined";return out;}
    if(!out.gyro_fresh){out.reason="gyro_history_stale";return out;}
    if(!last_flow_acquisition_us_){out.reason="awaiting_flow_evidence";return out;}
    if(!out.flow_fresh){out.reason="flow_unavailable";return out;}
    out.eligible=true;out.coasting=out.flow_age_us!=0;out.reason=out.coasting?"bounded_coasting":"tracking";
    return out;
}
std::array<double,3> ExposureFilter::gyroError()const{
    return clones_.empty()?std::array<double,3>{}:std::array<double,3>{clones_.back().x[6],clones_.back().x[7],clones_.back().x[8]};
}
bool ExposureFilter::fullCovarianceValid()const{return valid_&&detail::covariancePsd(covariance_,covariance_.n);}
ExposureMomentAudit ExposureFilter::momentAudit()const{
    ExposureMomentAudit out;out.stride=stride();out.dimension=covariance_.n;out.covariance=covariance_.values;
    if(settings_.exact_known_geometry_products&&!clones_.empty()){
        const size_t last=stride()*(clones_.size()-1);for(size_t i=0;i<4;++i)out.marginals[i]=product_moments_.marginal(last+i);}
    return out;
}
ExposureBounds ExposureFilter::bounds(uint64_t now,double risk,unsigned family_coordinates)const{
    ExposureBounds out;out.epoch=epoch_;out.calibration_revision=settings_.prior.calibration_revision;
    out.evaluated_host_us=now;out.joint_risk=risk;out.family_coordinates=family_coordinates;
    out.flow_stream=flow_stream_;out.flow_sequence=last_flow_sequence_;out.last_flow_acquisition_us=last_flow_acquisition_us_;
    out.accepted_exposures=diagnostics_.accepted;
    if(!clones_.empty()){const auto& k=clones_.back().input;out.gyro_stream=k.stream;out.gyro_sequence=k.sequence;out.acquisition_us=k.acquisition_us;}
    if(!settings_.exact_known_geometry_products)return out;
    if(!valid_){out.reason=diagnostics_.reason;return out;}
    if(!settings_.gaussian_consistency_oracle){out.reason="guarded_selection_unqualified";return out;}
    const auto current=health(now);if(!current.eligible){out.reason=current.reason;return out;}
    if(family_coordinates<4){out.reason="invalid_bound_risk_budget";return out;}
    const size_t last=stride()*(clones_.size()-1);
    for(size_t i=0;i<4;++i){out.intervals[i]=product_bounds::interval(product_moments_.marginal(last+i),risk,family_coordinates);
        if(!out.intervals[i].valid){out.reason="invalid_bound_model_or_budget";return out;}}
    out.computed=true;out.reason="unconditional_model_bound_only";return out;
}
bool ExposureFilter::boundSnapshotMatches(const ExposureBounds& out,uint64_t now)const{
    if(!settings_.exact_known_geometry_products||!settings_.gaussian_consistency_oracle||!out.computed||clones_.empty()||
       now<out.evaluated_host_us||!health(now).eligible)return false;
    const auto& k=clones_.back().input;
    return out.epoch==epoch_&&out.calibration_revision==settings_.prior.calibration_revision&&
        out.gyro_stream==k.stream&&out.gyro_sequence==k.sequence&&out.acquisition_us==k.acquisition_us&&
        out.flow_stream==flow_stream_&&out.flow_sequence==last_flow_sequence_&&out.last_flow_acquisition_us==last_flow_acquisition_us_&&
        out.accepted_exposures==diagnostics_.accepted;
}
}

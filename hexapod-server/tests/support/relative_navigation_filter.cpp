#include "relative_navigation_filter.hpp"
#include "relative_navigation_covariance.hpp"
#include <algorithm>
#include <cmath>
namespace test_local::relative_navigation {
namespace {
template<size_t N>using Matrix=std::array<std::array<double,N>,N>;
template<size_t N>bool psd(const Matrix<N>& input){
    return detail::covariancePsd(input,N);
}
Covariance multiply(const Covariance& a,const Covariance& b){
    Covariance result{};for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<6;++k)result[i][j]+=a[i][k]*b[k][j];return result;
}
Covariance transpose(const Covariance& a){Covariance b{};for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)b[i][j]=a[j][i];return b;}
Covariance identity(){Covariance m{};for(size_t i=0;i<6;++i)m[i][i]=1;return m;}
void symmetrise(Covariance& p){for(size_t i=0;i<6;++i)for(size_t j=i+1;j<6;++j)p[i][j]=p[j][i]=.5*(p[i][j]+p[j][i]);}
bool finite(const State& s){return std::all_of(s.x.begin(),s.x.end(),[](double v){return std::isfinite(v);})&&std::hypot(s.x[2],s.x[3])<=.5&&
    (s.calibration_revision?jointPositiveSemidefinite(s):positiveSemidefinite(s.covariance));}
bool jacobianValid(const CalibrationVector& j,uint64_t revision){
    return std::all_of(j.begin(),j.end(),[&](double v){return std::isfinite(v)&&std::abs(v)<=100&&(revision||v==0);});
}
bool gyroValid(const Gyro& g){return g.stream&&g.sequence&&g.acquisition_us&&std::isfinite(g.yaw_rate_radps)&&std::abs(g.yaw_rate_radps)<=.5&&jacobianValid(g.calibration_jacobian,g.calibration_revision);}
bool same(const Flow& a,const Flow& b){return a.stream==b.stream&&a.sequence==b.sequence&&a.acquisition_us==b.acquisition_us&&a.level_body_velocity_mps==b.level_body_velocity_mps&&a.noise==b.noise&&a.cross==b.cross&&a.calibration_revision==b.calibration_revision&&a.calibration_jacobian==b.calibration_jacobian&&a.calibration_velocity_model==b.calibration_velocity_model&&a.calibration_velocity_sensitivity==b.calibration_velocity_sensitivity;}
}
bool positiveSemidefinite(const Covariance& p){return psd<6>(p);}
bool jointPositiveSemidefinite(const State& state){
    Matrix<6+kCalibrationSize> joint{};
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)joint[i][j]=state.covariance[i][j];
    for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j)
        joint[i][j+6]=joint[j+6][i]=state.calibration_cross[i][j];
    for(size_t i=0;i<kCalibrationSize;++i)for(size_t j=0;j<kCalibrationSize;++j)
        joint[i+6][j+6]=state.calibration_covariance[i][j];
    return psd<6+kCalibrationSize>(joint);
}
bool Filter::settingsValid()const{
    for(double v:{settings_.acceleration_density,settings_.gyro_density,settings_.bias_walk_density,settings_.initial_velocity_std,settings_.initial_bias_std})
        if(!std::isfinite(v)||v<=0||v>1)return false;
    if(!psd<kCalibrationSize>(settings_.calibration_covariance))return false;
    for(size_t i=0;i<kCalibrationSize;++i){
        if(settings_.calibration_covariance[i][i]>.01)return false;
        if(settings_.calibration_covariance[i][i]>0&&!settings_.calibration_revision)return false;
    }
    return settings_.lag_us>=50000&&settings_.lag_us<=500000&&settings_.max_gyro_gap_us>0&&settings_.max_gyro_gap_us<=50000&&settings_.maximum_nodes>=2&&settings_.maximum_nodes<=128;
}
bool Filter::start(const Gyro& gyro,double yaw){
    if(!settingsValid()||!gyroValid(gyro)||gyro.calibration_revision!=settings_.calibration_revision||!std::isfinite(yaw)){current_.valid=false;reason_="invalid_initialization";return false;}
    current_={};current_.x[4]=std::atan2(std::sin(yaw),std::cos(yaw));current_.valid=true;current_.epoch=++epoch_;
    current_.acquisition_us=gyro.acquisition_us;current_.covariance[2][2]=current_.covariance[3][3]=settings_.initial_velocity_std*settings_.initial_velocity_std;
    current_.covariance[5][5]=settings_.initial_bias_std*settings_.initial_bias_std;
    current_.calibration_revision=settings_.calibration_revision;
    current_.calibration_covariance=settings_.calibration_covariance;
    // Relative origin and initial frame orientation are definitions, not measured absolute pose.
    anchor_=current_;last_gyro_=gyro;flow_stream_=retired_flow_sequence_=0;nodes_.clear();last_update_nis_.reset();reason_="relative_epoch_started";return true;
}
bool Filter::propagate(State& s,const Gyro& gyro)const{
    if(!gyroValid(gyro)||gyro.calibration_revision!=s.calibration_revision||gyro.acquisition_us<=s.acquisition_us||gyro.acquisition_us-s.acquisition_us>settings_.max_gyro_gap_us)return false;
    const double dt=(gyro.acquisition_us-s.acquisition_us)*1e-6;
    auto f=identity();f[0][2]=f[1][3]=dt;f[4][5]=-dt;
    auto p=multiply(multiply(f,s.covariance),transpose(f));
    if(s.calibration_revision){
        StateCalibrationCross fc{},next{};CalibrationVector g{};
        for(size_t k=0;k<kCalibrationSize;++k)g[k]=-dt*gyro.calibration_jacobian[k];
        for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j)
            for(size_t k=0;k<6;++k)fc[i][j]+=f[i][k]*s.calibration_cross[k][j];
        next=fc;
        for(size_t i=0;i<6;++i)for(size_t k=0;k<kCalibrationSize;++k){
            p[i][4]+=fc[i][k]*g[k];p[4][i]+=fc[i][k]*g[k];
        }
        for(size_t i=0;i<kCalibrationSize;++i)for(size_t j=0;j<kCalibrationSize;++j){
            p[4][4]+=g[i]*s.calibration_covariance[i][j]*g[j];
            next[4][j]+=g[i]*s.calibration_covariance[i][j];
        }
        s.calibration_cross=next;
    }
    const double a=settings_.acceleration_density*settings_.acceleration_density;
    for(size_t axis=0;axis<2;++axis){p[axis][axis]+=a*dt*dt*dt/3;p[axis][axis+2]+=a*dt*dt/2;p[axis+2][axis]+=a*dt*dt/2;p[axis+2][axis+2]+=a*dt;}
    const double b=settings_.bias_walk_density*settings_.bias_walk_density;
    p[4][4]+=settings_.gyro_density*settings_.gyro_density*dt+b*dt*dt*dt/3;
    p[4][5]-=b*dt*dt/2;p[5][4]-=b*dt*dt/2;p[5][5]+=b*dt;
    s.x[0]+=s.x[2]*dt;s.x[1]+=s.x[3]*dt;s.x[4]+= (gyro.yaw_rate_radps-s.x[5])*dt;
    s.x[4]=std::atan2(std::sin(s.x[4]),std::cos(s.x[4]));s.covariance=p;s.acquisition_us=gyro.acquisition_us;
    symmetrise(s.covariance);return finite(s);
}
bool Filter::predict(const Gyro& gyro){
    if(!current_.valid){reason_="epoch_required";return false;}
    if(gyro.calibration_revision!=current_.calibration_revision){current_.valid=false;reason_="calibration_reference_changed";return false;}
    if(gyro.stream!=last_gyro_.stream){current_.valid=false;reason_="gyro_source_changed";return false;}
    if(gyro.sequence==last_gyro_.sequence&&gyro.acquisition_us==last_gyro_.acquisition_us&&gyro.yaw_rate_radps==last_gyro_.yaw_rate_radps&&gyro.calibration_jacobian==last_gyro_.calibration_jacobian){reason_="duplicate_gyro";return true;}
    if(gyro.sequence<=last_gyro_.sequence||!gyroValid(gyro)){reason_="invalid_gyro_identity";current_.valid=false;return false;}
    State next=current_;if(!propagate(next,gyro)){reason_="gyro_time_gap_or_invalid_state";current_.valid=false;return false;}
    nodes_.push_back({gyro,std::nullopt,next});current_=next;last_gyro_=gyro;
    while(!nodes_.empty()&&(nodes_.size()>settings_.maximum_nodes||current_.acquisition_us-nodes_.front().gyro.acquisition_us>settings_.lag_us)){
        anchor_=nodes_.front().posterior;if(nodes_.front().flow)retired_flow_sequence_=std::max(retired_flow_sequence_,nodes_.front().flow->sequence);nodes_.pop_front();
    }
    reason_="predicted_conditional_model";return true;
}
int Filter::measurement(State& state,const Flow& flow,double* nis_output)const{
    if(flow.calibration_revision!=state.calibration_revision||
       !jacobianValid(flow.calibration_jacobian[0],flow.calibration_revision)||
       !jacobianValid(flow.calibration_jacobian[1],flow.calibration_revision))return -1;
    if(!std::isfinite(flow.level_body_velocity_mps[0])||!std::isfinite(flow.level_body_velocity_mps[1])||
       std::hypot(flow.level_body_velocity_mps[0],flow.level_body_velocity_mps[1])>.5)return -1;
    if(flow.noise[0][0]<=0||flow.noise[1][1]<=0||!psd<2>(flow.noise))return -1;
    // A claimed cross covariance must form a PSD joint prior; do not silently
    // drop, shrink or invent correlation to make a candidate acceptable.
    Matrix<8> joint{};
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)joint[i][j]=state.covariance[i][j];
    for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j)joint[i][j+6]=joint[j+6][i]=flow.cross[i][j];
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)joint[i+6][j+6]=flow.noise[i][j];
    if(!psd<8>(joint))return -1;
    if(state.calibration_revision){
        // Validate white measurement noise against the FULL joint prior, not
        // just its active-state marginal. Parameters and white noise are independent.
        Matrix<8+kCalibrationSize> complete{};
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)complete[i][j]=state.covariance[i][j];
        for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j)
            complete[i][j+6]=complete[j+6][i]=state.calibration_cross[i][j];
        for(size_t i=0;i<kCalibrationSize;++i)for(size_t j=0;j<kCalibrationSize;++j)
            complete[i+6][j+6]=state.calibration_covariance[i][j];
        for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j)
            complete[i][j+6+kCalibrationSize]=complete[j+6+kCalibrationSize][i]=flow.cross[i][j];
        for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)
            complete[i+6+kCalibrationSize][j+6+kCalibrationSize]=flow.noise[i][j];
        if(!psd<8+kCalibrationSize>(complete))return -1;
    }
    const double c=std::cos(state.x[4]),s=std::sin(state.x[4]);
    const std::array<double,2> expected{c*state.x[2]+s*state.x[3],-s*state.x[2]+c*state.x[3]};
    auto calibration_h=flow.calibration_jacobian;
    if(flow.calibration_velocity_model){
        if(!flow.calibration_revision)return -1;
        // Bootstrap once from the measurement until motion has an estimate.
        // Subsequently derive the nuisance geometry from predicted state; a noisy
        // observation must not manufacture independent calibration information.
        const auto reference=state.accepted_updates?expected:flow.level_body_velocity_mps;
        for(size_t u=0;u<2;++u)for(size_t axis=0;axis<2;++axis){
            if(!jacobianValid(flow.calibration_velocity_sensitivity[u][axis],flow.calibration_revision))return -1;
            for(size_t k=0;k<kCalibrationSize;++k)
                calibration_h[axis][k]+=reference[u]*flow.calibration_velocity_sensitivity[u][axis][k];
        }
    }
    std::array<std::array<double,6>,2> h{};h[0][2]=c;h[0][3]=s;h[0][4]=expected[1];h[1][2]=-s;h[1][3]=c;h[1][4]=-expected[0];
    CrossNoise ph{};Noise innovation=flow.noise;
    for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j){ph[i][j]=flow.cross[i][j];for(size_t k=0;k<6;++k)ph[i][j]+=state.covariance[i][k]*h[j][k];}
    std::array<std::array<double,2>,kCalibrationSize> pc{};
    if(state.calibration_revision){
        for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<kCalibrationSize;++k)
            ph[i][j]+=state.calibration_cross[i][k]*calibration_h[j][k];
        for(size_t i=0;i<kCalibrationSize;++i)for(size_t j=0;j<2;++j){
            for(size_t k=0;k<6;++k)pc[i][j]+=state.calibration_cross[k][i]*h[j][k];
            for(size_t k=0;k<kCalibrationSize;++k)pc[i][j]+=state.calibration_covariance[i][k]*calibration_h[j][k];
        }
        for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<kCalibrationSize;++k)
            innovation[i][j]+=calibration_h[i][k]*pc[k][j];
    }
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<6;++k){
        innovation[i][j]+=h[i][k]*ph[k][j]+flow.cross[k][i]*h[j][k];
    }
    const double determinant=innovation[0][0]*innovation[1][1]-innovation[0][1]*innovation[1][0];
    if(!std::isfinite(determinant)||determinant<=1e-15||!psd<2>(innovation))return -1;
    const Noise inverse{{{innovation[1][1]/determinant,-innovation[0][1]/determinant},{-innovation[1][0]/determinant,innovation[0][0]/determinant}}};
    const std::array<double,2> residual{flow.level_body_velocity_mps[0]-expected[0],flow.level_body_velocity_mps[1]-expected[1]};
    double nis=0;for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)nis+=residual[i]*inverse[i][j]*residual[j];
    if(!std::isfinite(nis))return -1;
    if(nis_output)*nis_output=nis;
    if(nis>9.21)return 0;
    CrossNoise gain{};for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<2;++k)gain[i][j]+=ph[i][k]*inverse[k][j];
    auto a=identity();for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<2;++k)a[i][j]-=gain[i][k]*h[k][j];
    auto posterior=multiply(multiply(a,state.covariance),transpose(a));CrossNoise ac{};
    if(state.calibration_revision){
        // Block Joseph update with nuisance gain IDENTICALLY zero (Schmidt).
        // Its covariance stays fixed; retain active/nuisance correlations.
        StateCalibrationCross axc{},d{},dc{},next{};
        for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j){
            for(size_t k=0;k<6;++k)axc[i][j]+=a[i][k]*state.calibration_cross[k][j];
            for(size_t k=0;k<2;++k)d[i][j]-=gain[i][k]*calibration_h[k][j];
        }
        for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j){
            for(size_t k=0;k<kCalibrationSize;++k)dc[i][j]+=d[i][k]*state.calibration_covariance[k][j];
            next[i][j]=axc[i][j]+dc[i][j];
        }
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)for(size_t k=0;k<kCalibrationSize;++k)
            posterior[i][j]+=axc[i][k]*d[j][k]+d[i][k]*axc[j][k]+dc[i][k]*d[j][k];
        state.calibration_cross=next;
    }
    for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j)for(size_t k=0;k<6;++k)ac[i][j]+=a[i][k]*flow.cross[k][j];
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j){
        for(size_t u=0;u<2;++u){posterior[i][j]-=ac[i][u]*gain[j][u]+gain[i][u]*ac[j][u];
            for(size_t v=0;v<2;++v)posterior[i][j]+=gain[i][u]*flow.noise[u][v]*gain[j][v];}
    }
    for(size_t i=0;i<6;++i)for(size_t j=0;j<2;++j)state.x[i]+=gain[i][j]*residual[j];
    state.x[4]=std::atan2(std::sin(state.x[4]),std::cos(state.x[4]));state.covariance=posterior;symmetrise(state.covariance);
    state.last_nis=nis;++state.accepted_updates;return finite(state)?1:-1;
}
bool Filter::update(const Flow& flow){
    if(!current_.valid){reason_="epoch_required";return false;}
    if(flow.calibration_revision!=current_.calibration_revision){current_.valid=false;reason_="calibration_reference_changed";return false;}
    if(!flow.stream||!flow.sequence){reason_="invalid_flow_identity";return false;}
    if(flow_stream_&&flow.stream!=flow_stream_){current_.valid=false;reason_="flow_source_changed";return false;}
    if(flow.sequence<=retired_flow_sequence_||flow.acquisition_us<=anchor_.acquisition_us){reason_="expired_or_retired_flow";return false;}
    if(flow.acquisition_us>current_.acquisition_us){reason_="future_flow";return false;}
    for(const auto& node:nodes_)if(node.flow&&node.flow->sequence==flow.sequence){reason_=same(*node.flow,flow)?"duplicate_flow":"reused_flow_identity";return same(*node.flow,flow);}
    auto trial=nodes_;auto found=std::find_if(trial.begin(),trial.end(),[&](const auto& n){return n.gyro.acquisition_us==flow.acquisition_us;});
    if(found==trial.end()){reason_="unsupported_acquisition_grid";return false;}
    if(found->flow){reason_="flow_time_conflict";return false;}
    for(const auto& node:trial)if(node.flow&&((node.flow->sequence<flow.sequence)!=(node.flow->acquisition_us<flow.acquisition_us))){reason_="flow_sequence_time_mismatch";return false;}
    found->flow=flow;State state=anchor_;bool accepted=false;double nis=0;
    for(auto& node:trial){
        if(!propagate(state,node.gyro)){reason_="replay_prediction_rejected";return false;}
        if(node.flow){const auto result=measurement(state,*node.flow,node.flow->sequence==flow.sequence?&nis:nullptr);
            if(result<0){reason_="invalid_joint_covariance_or_state";return false;}
            if(node.flow->sequence==flow.sequence)accepted=result==1;
        }
        node.posterior=state;
    }
    nodes_=std::move(trial);current_=state;flow_stream_=flow.stream;last_update_nis_=nis;
    reason_=accepted?"accepted_delayed_or_current_flow":"innovation_rejected";return accepted;
}
}

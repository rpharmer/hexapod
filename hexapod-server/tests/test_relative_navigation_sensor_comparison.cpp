#include "support/relative_navigation_sensor_model.hpp"
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>
using namespace test_local::relative_navigation;
namespace {
unsigned checks=0;
void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
void near(double a,double b,double tolerance,const char* message){check(std::abs(a-b)<=tolerance,message);}
Vec3 vector(const std::array<double,3>& a){return {a[0],a[1],a[2]};}
double dot(const Vec3& a,const Vec3& b){return a.x*b.x+a.y*b.y+a.z*b.z;}
SensorInput exposure(double end,double width,double roll,double pitch,double rate,Vec3 velocity){
    SensorInput in;in.exposure_s=width;in.acquisition_interval_qualified=true;in.constant_motion_over_interval=true;in.mount.configured=true;
    in.mount.position_m={.032,-.021,.015};
    const auto mounting=Mat3::rotX(.07)*Mat3::rotZ(.11);
    const auto mx=mounting*Vec3{1,0,0},my=mounting*Vec3{0,-1,0};
    in.mount.x={mx.x,mx.y,mx.z};in.mount.y={my.x,my.y,my.z};
    const auto omega=eulerRatesToBodyAngularRate({roll,pitch,rate*end},{0,0,rate}).raw();
    in.value={0,0,omega.x,omega.y,omega.z,.17,roll,pitch,velocity.z};
    // Independent world-frame forward model, quadrature of apparent image motion.
    // The inverse under test works in body/level coordinates, not world truth.
    constexpr unsigned slices=64;
    for(unsigned k=0;k<slices;++k){
        const double time=end-width+(k+.5)*width/slices;
        const auto r=Mat3::rotZ(rate*time)*Mat3::rotY(pitch)*Mat3::rotX(roll);
        const auto axis=r*vector(hexapod_bridge::flow::beam(in.mount));
        const double range=(in.value[5]+(r*vector(in.mount.position_m)).z)/(-axis.z);
        const auto world_omega=r*omega;
        const auto sensor_velocity=velocity+cross(world_omega,r*vector(in.mount.position_m));
        const auto apparent=sensor_velocity+cross(world_omega,axis)*range;
        in.value[0]+=dot(apparent,r*vector(in.mount.x))/range/slices;
        in.value[1]+=dot(apparent,r*vector(in.mount.y))/range/slices;
    }
    return in;
}
SensorNoise whiteNoise(){
    SensorNoise n;n.stddev={.003,.003,.012,.012,.012,.002,.001,.001,0};
    n.height_error_independent_per_exposure=true;return n;
}
void geometryAndContract(){
    for(double roll:{-.12,0.,.12})for(double pitch:{-.10,0.,.10})for(double rate:{-.3,0.,.3}){
        const auto input=exposure(1,.04,roll,pitch,rate,{.12,-.06,.01});
        SensorProjection p;std::string reason;check(projectSensor(input,p,reason),"tilted exposure inverse");
        const auto expected=Mat3::rotZ(-rate)*Vec3{.12,-.06,.01};
        near(p.level_body_velocity[0],expected.x,1e-7,"world-frame oracle vx");
        near(p.level_body_velocity[1],expected.y,1e-7,"world-frame oracle vy");
        near(p.yaw_rate,rate,1e-12,"body gyro is not Euler yaw derivative");
        Flow f;check(makeSensorFlow(input,whiteNoise(),2,1,1020000,true,f,p,reason),"projection covariance");
        check(f.noise[0][0]*f.noise[1][1]>f.noise[0][1]*f.noise[1][0],"positive propagated covariance");
        check(std::abs(f.noise[0][1])>1e-10,"shared height/gyro must retain XY correlation");
        check(std::hypot(f.cross[4][0],f.cross[4][1])>1e-9,"shared prediction/measurement correlation");
    }
    auto in=exposure(1,.04,.12,-.10,.3,{.12,-.06,0});SensorProjection p;std::string reason;
    check(projectSensor(in,p,reason),"contract nominal");const auto correct=p.level_body_velocity;
    auto wrong=in;wrong.exposure_s=.000001;check(projectSensor(wrong,p,reason),"endpoint-negative control");
    check(std::hypot(p.level_body_velocity[0]-correct[0],p.level_body_velocity[1]-correct[1])>.0005,"mean is not endpoint sample");
    wrong=in;wrong.value[2]=wrong.value[3]=wrong.value[4]=0;check(projectSensor(wrong,p,reason),"rotation-negative control");
    check(std::hypot(p.level_body_velocity[0]-correct[0],p.level_body_velocity[1]-correct[1])>.005,"rotation/lever compensation matters");
    check(std::abs(in.value[4]-.3)>.001,"tilted gyro Z cannot be used as yaw rate");
    wrong=in;wrong.acquisition_interval_qualified=false;
    check(!projectSensor(wrong,p,reason)&&reason=="acquisition_interval_unqualified","receipt time is not acquisition interval");
    wrong=in;wrong.constant_motion_over_interval=false;
    check(!projectSensor(wrong,p,reason)&&reason=="interval_motion_model_unqualified","changing motion needs interval model");
    wrong=in;wrong.value[6]=.8;check(!projectSensor(wrong,p,reason),"excess tilt rejected");
    wrong=in;wrong.value[5]=.01;check(!projectSensor(wrong,p,reason),"low height rejected");
    wrong=in;wrong.value[0]=std::numeric_limits<double>::quiet_NaN();
    check(!projectSensor(wrong,p,reason),"non-finite image motion rejected");
    wrong=in;wrong.mount.y=wrong.mount.x;check(!projectSensor(wrong,p,reason),"singular mount rejected");
    wrong=in;wrong.mount.configured=false;check(!projectSensor(wrong,p,reason),"undeclared mount rejected");
    auto noise=whiteNoise();noise.height_error_independent_per_exposure=false;Flow f;
    check(!makeSensorFlow(in,noise,2,1,1020000,true,f,p,reason)&&reason=="persistent_height_error_not_modeled","colored height cannot be hidden in white R");
    noise=whiteNoise();noise.stddev[0]=-1;check(!makeSensorFlow(in,noise,2,1,1020000,true,f,p,reason),"invalid uncertainty rejected");
    check(makeSensorFlow(in,whiteNoise(),2,1,1020000,true,f,p,reason,42),"affine calibration model");
    auto moved=in;moved.value[0]+=.01;moved.value[1]-=.005;
    SensorProjection independent;check(projectSensor(moved,independent,reason),"independent calibration linearization");
    for(size_t axis=0;axis<2;++axis)for(size_t k=0;k<kCalibrationSize;++k){
        double expected=f.calibration_jacobian[axis][k];
        for(size_t u=0;u<2;++u)expected+=f.calibration_velocity_sensitivity[u][axis][k]*independent.level_body_velocity[u];
        near(expected,independent.calibration_velocity_jacobian[axis][k],2e-7,"calibration sensitivity depends on predicted motion, not noise");
    }
}
Gyro gyro(unsigned i,double rate,uint64_t step=20000){return {1,i+1,1000000+i*step,rate};}
void timingAndCadence(){
    for(uint64_t step:{5000ULL,10000ULL,20000ULL}){
        Filter ordered,delayed;check(ordered.start(gyro(0,.2,step))&&delayed.start(gyro(0,.2,step)),"timing start");
        std::vector<Flow> packets;
        for(unsigned i=1;i<=2000000/step;++i){
            check(ordered.predict(gyro(i,.2,step))&&delayed.predict(gyro(i,.2,step)),"timing predict");
            if(i*step%20000==0){
                const auto input=exposure(i*step*1e-6,.02,.12,-.10,.2,{.10,.05,0});Flow f;SensorProjection p;std::string reason;
                // Noise is a declared diagnostic uncertainty; exact inputs here.
                check(makeSensorFlow(input,whiteNoise(),2,packets.size()+1,gyro(i,.2,step).acquisition_us,false,f,p,reason),"timing packet");
                packets.push_back(f);check(ordered.update(f),"timing ordered");
                if(packets.size()>5)check(delayed.update(packets[packets.size()-6]),"100 ms delayed");
            }
        }
        for(size_t k=packets.size()-5;k<packets.size();++k)check(delayed.update(packets[k]),"delay flush");
        for(size_t i=0;i<6;++i){
            near(ordered.state().x[i],delayed.state().x[i],1e-12,"acquisition/receipt order independence");
            for(size_t j=0;j<6;++j)near(ordered.state().covariance[i][j],delayed.state().covariance[i][j],1e-12,"delayed covariance equality");
        }
        near(ordered.state().x[0],.20,.002,"exposure cadence x");near(ordered.state().x[1],.10,.002,"exposure cadence y");
        const auto saved=delayed.state();
        auto receipt_alias=packets.back();receipt_alias.sequence+=1;receipt_alias.acquisition_us+=100000;
        check(!delayed.update(receipt_alias)&&delayed.reason()=="future_flow","arrival cannot substitute acquisition");
        near(delayed.state().x[0],saved.x[0],0,"bad time preserves candidate");
    }
}
template<size_t N>double neesComponents(const State& s,const std::array<size_t,N>& index,const std::array<double,N>& truth){
    // Full joint statistic; diagonal-only checks would miss correlation.
    std::array<std::array<double,N+1>,N> a{};std::array<double,N> e{};
    for(size_t i=0;i<N;++i){e[i]=truth[i]-s.x[index[i]];for(size_t j=0;j<N;++j)a[i][j]=s.covariance[index[i]][index[j]];a[i][N]=e[i];}
    for(size_t k=0;k<N;++k){
        size_t pivot=k;for(size_t i=k+1;i<N;++i)if(std::abs(a[i][k])>std::abs(a[pivot][k]))pivot=i;
        check(std::abs(a[pivot][k])>1e-18,"NEES covariance invertible");std::swap(a[k],a[pivot]);
        const double d=a[k][k];for(size_t j=k;j<N+1;++j)a[k][j]/=d;
        for(size_t i=0;i<N;++i)if(i!=k){const double b=a[i][k];for(size_t j=k;j<N+1;++j)a[i][j]-=b*a[k][j];}
    }
    double result=0;for(size_t i=0;i<N;++i)result+=e[i]*a[i][N];
    check(std::isfinite(result)&&result>=0,"finite joint NEES");return result;
}
double nees(const State& s,const Vec3& position,const Vec3& velocity){
    return neesComponents<4>(s,{0,1,2,3},{position.x,position.y,velocity.x,velocity.y});
}
std::array<double,2> matchedPriorOneStep(bool considered=false){
    // Unlike the long constant-velocity screen, this ensemble samples the actual
    // declared initial velocity prior. Velocity+relative-yaw covariance is full rank.
    constexpr unsigned seeds=4096;double total_nis=0,total_nees=0;
    for(unsigned seed=0;seed<seeds;++seed){
        std::mt19937 generator(30000+seed);std::normal_distribution<double> gaussian(0,1);
        const Vec3 velocity{.03*gaussian(generator),.03*gaussian(generator),0};
        auto input=exposure(.02,.02,.12,-.10,.2,velocity);auto noise=whiteNoise();
        CalibrationVector fixed{};
        const CalibrationVector calibration_std{.002,.001,.001,.001,.003,.003,.003,.002,.002};
        if(considered){
            noise.stddev[5]=0;
            for(size_t k=0;k<kCalibrationSize;++k)fixed[k]=calibration_std[k]*gaussian(generator);
        }
        SensorProjection nominal;std::string reason;check(projectSensor(input,nominal,reason),"matched prior nominal");
        Settings settings;settings.initial_velocity_std=.03;settings.initial_bias_std=1e-7;settings.bias_walk_density=1e-7;
        settings.acceleration_density=.00005;double variance=0;
        if(considered){
            settings.calibration_revision=42;
            for(size_t k=0;k<kCalibrationSize;++k)settings.calibration_covariance[k][k]=calibration_std[k]*calibration_std[k];
        }
        for(size_t k=0;k<kInputSize;++k)variance+=std::pow(nominal.yaw_rate_jacobian[k]*noise.stddev[k],2);
        settings.gyro_density=std::sqrt(variance*.02);
        for(size_t k=0;k<kInputSize;++k)input.value[k]+=noise.stddev[k]*gaussian(generator);
        if(considered){
            input.value[5]+=fixed[0];input.value[6]+=fixed[7];input.value[7]+=fixed[8];
            for(size_t k=0;k<3;++k)input.mount.position_m[k]+=fixed[k+1];
            const auto rotation=Mat3::rotX(fixed[4])*Mat3::rotY(fixed[5])*Mat3::rotZ(fixed[6]);
            const auto x=rotation*vector(input.mount.x),y=rotation*vector(input.mount.y);
            input.mount.x={x.x,x.y,x.z};input.mount.y={y.x,y.y,y.z};
        }
        Flow f;SensorProjection measured;
        check(makeSensorFlow(input,noise,2,1,1020000,true,f,measured,reason,settings.calibration_revision),"matched prior noisy projection");
        auto initial=gyro(0,.2),current=gyro(1,measured.yaw_rate);
        initial.calibration_revision=current.calibration_revision=settings.calibration_revision;
        if(considered)current.calibration_jacobian=measured.calibration_yaw_rate_jacobian;
        Filter filter(settings);check(filter.start(initial)&&filter.predict(current),"matched prior prediction");
        const bool accepted=filter.update(f);check(accepted||filter.reason()=="innovation_rejected","matched prior finite measurement");
        check(filter.lastUpdateNis().has_value(),"matched prior NIS");total_nis+=*filter.lastUpdateNis();
        total_nees+=neesComponents<3>(filter.state(),{2,3,4},{velocity.x,velocity.y,.004});
    }
    const std::array<double,2> result{total_nis/seeds,total_nees/seeds};
    check(result[0]>1.6&&result[0]<2.4,"matched prior innovation consistency");
    check(result[1]>2.4&&result[1]<3.6,"matched prior velocity/yaw consistency");
    return result;
}
struct Score {double nis{},nees{},position_error{},rejections{},position_coverage{},position_variance{};};
Score ensemble(unsigned seeds,bool persistent_height,bool shared,bool considered=false,bool mounting=false,bool matched_initial=false,bool noisy_geometry=false){
    Score score;constexpr unsigned count=100;constexpr double dt=.02;
    for(unsigned seed=0;seed<seeds;++seed){
        std::mt19937 generator(7000+seed);std::normal_distribution<double> gaussian(0,1);
        const Vec3 velocity{(matched_initial?0:.10)+(matched_initial?.03:.01)*gaussian(generator),
                            (matched_initial?0:.05)+(matched_initial?.03:.01)*gaussian(generator),0};
        const double fixed_height=whiteNoise().stddev[5]*gaussian(generator);
        const CalibrationVector calibration_std{.002,.001,.001,.001,.003,.003,.003,.002,.002};
        CalibrationVector fixed{};fixed[0]=fixed_height;
        if(mounting)for(size_t k=1;k<kCalibrationSize;++k)fixed[k]=calibration_std[k]*gaussian(generator);
        const auto nominal=exposure(dt,dt,.12,-.10,.2,velocity);SensorProjection nominal_projection;std::string reason;
        check(projectSensor(nominal,nominal_projection,reason),"ensemble model");
        double yaw_variance=0;
        for(size_t k=0;k<kInputSize;++k)yaw_variance+=std::pow(nominal_projection.yaw_rate_jacobian[k]*whiteNoise().stddev[k],2);
        Settings settings;settings.gyro_density=std::sqrt(yaw_variance*dt);
        settings.acceleration_density=.00005;settings.initial_bias_std=.0000001;settings.bias_walk_density=.0000001;
        if(matched_initial)settings.initial_velocity_std=.03;
        if(considered){
            settings.calibration_revision=42;
            settings.calibration_covariance[0][0]=calibration_std[0]*calibration_std[0];
            if(mounting)for(size_t k=1;k<kCalibrationSize;++k)settings.calibration_covariance[k][k]=calibration_std[k]*calibration_std[k];
        }
        auto initial=gyro(0,.2);initial.calibration_revision=settings.calibration_revision;
        Filter filter(settings),delayed(settings);check(filter.start(initial),"ensemble start");double nis_sum=0;
        const bool check_delay=seed<8;std::vector<Flow> pending;
        if(check_delay)check(delayed.start(initial),"noisy delayed start");
        for(unsigned i=1;i<=count;++i){
            auto input=exposure(i*dt,dt,.12,-.10,.2,velocity);auto noise=whiteNoise();
            if(considered)noise.stddev[5]=0; // Same fixed height prior, not duplicated in white R.
            for(size_t k=0;k<kInputSize;++k)input.value[k]+=noise.stddev[k]*gaussian(generator);
            if(persistent_height)input.value[5]=.17+fixed_height;
            if(mounting){
                for(size_t k=0;k<3;++k)input.mount.position_m[k]+=fixed[k+1];
                const auto rotation=Mat3::rotX(fixed[4])*Mat3::rotY(fixed[5])*Mat3::rotZ(fixed[6]);
                const auto x=rotation*vector(input.mount.x),y=rotation*vector(input.mount.y);
                input.mount.x={x.x,x.y,x.z};input.mount.y={y.x,y.y,y.z};
                input.value[6]+=fixed[7];input.value[7]+=fixed[8];
            }
            Flow f;SensorProjection p;
            // Negative control deliberately MISDECLARES persistent height as white.
            // It never enables a runtime path and is expected to be inconsistent.
            check(makeSensorFlow(input,noise,2,i,gyro(i,0).acquisition_us,shared,f,p,reason,settings.calibration_revision),"ensemble packet");
            if(noisy_geometry){
                // Deliberately recreate the data-dependent nuisance Jacobian bug.
                // Same parameter priors and white R; only the linearization differs.
                check(considered,"noisy geometry negative control requires consider model");
                f.calibration_velocity_model=false;
                f.calibration_jacobian=p.calibration_velocity_jacobian;
            }
            auto current_gyro=gyro(i,p.yaw_rate);current_gyro.calibration_revision=settings.calibration_revision;
            if(considered)current_gyro.calibration_jacobian=p.calibration_yaw_rate_jacobian;
            check(filter.predict(current_gyro),"ensemble prediction");
            if(check_delay){
                check(delayed.predict(current_gyro),"noisy delayed prediction");
                pending.push_back(f);
                if(pending.size()>5){
                    const bool accepted_delayed=delayed.update(pending[pending.size()-6]);
                    check(accepted_delayed||delayed.reason()=="innovation_rejected","noisy delayed valid update");
                }
            }
            const bool accepted=filter.update(f);
            check(accepted||filter.reason()=="innovation_rejected","ensemble update finite");
            check(filter.lastUpdateNis().has_value(),"NIS available including rejection");
            nis_sum+=*filter.lastUpdateNis();if(!accepted)score.rejections+=1;
            check(positiveSemidefinite(filter.state().covariance),"ensemble joint PSD");
            if(considered){
                check(filter.state().calibration_covariance==settings.calibration_covariance,"flow does not learn height/mount/attitude calibration");
                check(jointPositiveSemidefinite(filter.state()),"considered ensemble FULL joint PSD");
            }
        }
        const auto& state=filter.state();
        if(check_delay){
            for(size_t k=pending.size()-5;k<pending.size();++k){
                const bool accepted=delayed.update(pending[k]);
                check(accepted||delayed.reason()=="innovation_rejected","noisy delayed flush");
            }
            for(size_t i=0;i<6;++i){
                near(state.x[i],delayed.state().x[i],1e-12,"shared-error delayed state");
                for(size_t j=0;j<6;++j)near(state.covariance[i][j],delayed.state().covariance[i][j],1e-12,"shared-error delayed covariance");
            }
            check(state.accepted_updates==delayed.state().accepted_updates,"delayed rejection decisions");
            check(state.calibration_covariance==delayed.state().calibration_covariance,"delayed persistent prior");
            for(size_t i=0;i<6;++i)for(size_t k=0;k<kCalibrationSize;++k)
                near(state.calibration_cross[i][k],delayed.state().calibration_cross[i][k],1e-12,"delayed persistent cross");
        }
        score.nis+=nis_sum/count;score.nees+=nees(state,velocity*(count*dt),velocity);
        score.position_error+=std::hypot(state.x[0]-velocity.x*count*dt,state.x[1]-velocity.y*count*dt);
        const double position_nees=neesComponents<2>(state,{0,1},{velocity.x*count*dt,velocity.y*count*dt});
        score.position_coverage+=position_nees<=5.991?1:0;
        score.position_variance+=state.covariance[0][0]+state.covariance[1][1];
    }
    score.nis/=seeds;score.nees/=seeds;score.position_error/=seeds;score.rejections/=seeds*count;
    score.position_coverage/=seeds;score.position_variance/=seeds;return score;
}
void print(const char* name,const Score& s){
    std::cout<<",\""<<name<<"\":{\"mean_nis_2d\":"<<s.nis<<",\"mean_nees_4d\":"<<s.nees
             <<",\"mean_position_error_m\":"<<s.position_error<<",\"rejection_fraction\":"<<s.rejections
             <<",\"position_95_ellipse_coverage\":"<<s.position_coverage<<",\"mean_position_variance_trace_m2\":"<<s.position_variance<<"}";
}
}
int main(){try{
    geometryAndContract();timingAndCadence();
    const auto matched=matchedPriorOneStep();
    const auto matched_consider=matchedPriorOneStep(true);
    constexpr unsigned seeds=128;
    const auto correct=ensemble(seeds,false,true),independent=ensemble(seeds,false,false),colored=ensemble(seeds,true,true);
    const auto considered_height=ensemble(seeds,true,true,true),ignored_mount=ensemble(seeds,true,true,false,true),
               considered_mount=ensemble(seeds,true,true,true,true);
    const auto matched_calibration=ensemble(512,true,true,true,true,true);
    const auto noisy_geometry=ensemble(seeds,true,true,true,true,false,true);
    // Broad fixed statistical screen, not physical calibration. The exact means
    // are retained for review; negative controls must not be promoted.
    check(correct.nis>.8&&correct.nis<3.2,"white-model innovation consistency");
    check(correct.nees>1.6&&correct.nees<6.4,"bounded conservative long-sequence uncertainty screen");
    check(correct.rejections<.04,"white-model outlier fraction");
    check(colored.nees>correct.nees*2,"persistent-height negative control detects false confidence");
    check(considered_height.nees<6.4&&considered_height.nees<colored.nees/2,"considered height controls false confidence");
    check(considered_mount.nees<6.4&&considered_mount.nees<ignored_mount.nees/2,"considered mount/attitude controls false confidence");
    const auto coverage_screen=[](double coverage,unsigned n){
        return std::abs(coverage-.95)<=3*std::sqrt(.95*.05/n);
    };
    check(coverage_screen(considered_height.position_coverage,seeds)&&coverage_screen(considered_mount.position_coverage,seeds),"persistent uncertainty 95-percent coverage screen");
    check(coverage_screen(matched_calibration.position_coverage,512),"matched initial 95-percent coverage screen");
    check(!coverage_screen(noisy_geometry.position_coverage,seeds),"noisy calibration geometry negative control under-covers");
    std::cout<<std::setprecision(12)<<"{\"status\":\"passed\",\"scope\":\"test_local_declared_virtual_interval_model\",\"hardware_opened\":false,"
             <<"\"control_qualified\":false,\"shadow_integrated\":false,\"seeds_per_case\":"<<seeds<<",\"checks\":"<<checks
             <<",\"considered_parameters\":9,\"calibration_gain_zero\":true,\"calibration_prior_immutable\":true"
             <<",\"matched_prior_one_step\":{\"seeds\":4096,\"mean_nis_2d\":"<<matched[0]<<",\"mean_nees_velocity_yaw_3d\":"<<matched[1]<<"}";
    std::cout<<",\"matched_prior_considered_one_step\":{\"seeds\":4096,\"mean_nis_2d\":"<<matched_consider[0]
             <<",\"mean_nees_velocity_yaw_3d\":"<<matched_consider[1]<<"}";
    print("shared_white",correct);print("incorrect_independence",independent);print("incorrect_white_height",colored);
    print("considered_height",considered_height);print("ignored_mount_attitude",ignored_mount);print("considered_mount_attitude",considered_mount);
    print("matched_initial_considered_mount",matched_calibration);print("incorrect_noisy_calibration_geometry",noisy_geometry);std::cout<<"}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}

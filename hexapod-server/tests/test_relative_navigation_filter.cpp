#include "support/relative_navigation_filter.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>
using namespace test_local::relative_navigation;
namespace {
unsigned checks=0;
void require(bool value,const char* label){++checks;if(!value)throw std::runtime_error(label);}
void near(double a,double b,double tolerance,const char* label){require(std::abs(a-b)<=tolerance,label);}
Gyro gyro(uint64_t index,uint64_t step=10000,double rate=0){return {1,index+1,1000000+index*step,rate};}
Flow flow(uint64_t index,uint64_t step=10000,double yaw=0){
    Flow f;f.stream=2;f.sequence=index;f.acquisition_us=gyro(index,step).acquisition_us;
    f.level_body_velocity_mps={.10*std::cos(yaw)+.05*std::sin(yaw),-.10*std::sin(yaw)+.05*std::cos(yaw)};
    return f;
}
void sameState(const State& a,const State& b,double tolerance=0){
    require(a.acquisition_us==b.acquisition_us&&a.accepted_updates==b.accepted_updates,"state identity");
    for(size_t i=0;i<6;++i){near(a.x[i],b.x[i],tolerance,"state equality");for(size_t j=0;j<6;++j)near(a.covariance[i][j],b.covariance[i][j],tolerance,"covariance equality");}
}
State run(uint64_t step,double rate=0,double frame=0){
    Filter filter;require(filter.start(gyro(0,step,rate),frame),"start");
    for(uint64_t i=1;i<=3000000/step;++i){
        require(filter.predict(gyro(i,step,rate)),"prediction");
        if(i*step%20000==0)require(filter.update(flow(i,step,rate*i*step*1e-6)),"flow update");
        require(positiveSemidefinite(filter.state().covariance),"joint covariance PSD");
    }
    require(filter.historySize()<=128,"bounded history");return filter.state();
}
void straightAndCadence(){
    const auto a=run(5000),b=run(10000),c=run(20000);
    for(const auto& s:{a,b,c}){
        near(s.x[2],.10,.001,"vx");near(s.x[3],.05,.001,"vy");
        near(s.x[0],.298,.006,"relative x");near(s.x[1],.149,.003,"relative y");
        require(s.covariance[0][2]>0,"position/velocity cross covariance");
        require(s.covariance[4][4]>0,"yaw uncertainty grows without absolute heading");
    }
    near(a.x[0],c.x[0],.002,"cadence position");
}
void rotationAndGauge(){
    const auto a=run(10000,.2),b=run(10000,.2,1.5707963267948966);
    near(a.x[2],.10,.002,"rotating vx");near(a.x[3],.05,.002,"rotating vy");
    require(std::abs(a.covariance[2][4])+std::abs(a.covariance[3][4])>1e-8,"yaw/velocity coupling");
    near(b.x[0],-a.x[1],1e-10,"relative-frame gauge x");near(b.x[1],a.x[0],1e-10,"relative-frame gauge y");
    near(b.x[2],-a.x[3],1e-10,"relative-frame gauge vx");near(b.x[3],a.x[2],1e-10,"relative-frame gauge vy");
    near(b.x[4]-a.x[4],1.5707963267948966,1e-10,"no absolute heading injected");
    // Covariance must transform with the selected relative frame.
    const std::array<size_t,6> map{1,0,3,2,4,5};const std::array<double,6> sign{-1,1,-1,1,1,1};
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)
        near(b.covariance[i][j],sign[i]*sign[j]*a.covariance[map[i]][map[j]],1e-10,"gauge covariance");
}
void delayAndIdentity(){
    Filter ordered,delayed;require(ordered.start(gyro(0))&&delayed.start(gyro(0)),"delay start");
    for(uint64_t i=1;i<=200;++i){
        require(ordered.predict(gyro(i,10000,.1))&&delayed.predict(gyro(i,10000,.1)),"delay gyro");
        if(i%2==0)require(ordered.update(flow(i,10000,.001*i)),"ordered flow");
        if(i>10&&(i-10)%2==0)require(delayed.update(flow(i-10,10000,.001*(i-10))),"delayed flow");
    }
    for(uint64_t i=192;i<=200;i+=2)require(delayed.update(flow(i,10000,.001*i)),"flush delay");
    sameState(ordered.state(),delayed.state(),1e-12);
    const auto saved=delayed.state();
    require(delayed.predict(gyro(200,10000,.1)),"duplicate gyro");
    require(delayed.update(flow(200,10000,.2)),"duplicate flow");sameState(saved,delayed.state());
    auto reused=flow(200,10000,.2);reused.level_body_velocity_mps[0]+=.001;
    require(!delayed.update(reused)&&delayed.reason()=="reused_flow_identity","changed duplicate rejected");sameState(saved,delayed.state());
    require(!delayed.update(flow(202))&&delayed.reason()=="future_flow","future rejected");sameState(saved,delayed.state());
    auto offgrid=flow(199);offgrid.acquisition_us+=100;
    require(!delayed.update(offgrid)&&delayed.reason()=="unsupported_acquisition_grid","unmatched clock grid");sameState(saved,delayed.state());
    require(!delayed.update(flow(1)),"retired flow rejected");sameState(saved,delayed.state());
    auto crossed=flow(199,10000,.199);crossed.sequence=201;
    require(!delayed.update(crossed)&&delayed.reason()=="flow_sequence_time_mismatch","sequence/time crossing rejected");sameState(saved,delayed.state());
    // Reverse arrival order within the lag must replay identically.
    Filter reversed;require(reversed.start(gyro(0)),"reverse start");
    for(uint64_t i=1;i<=20;++i)require(reversed.predict(gyro(i,10000,.1)),"reverse gyro");
    for(uint64_t i=20;i>=2;i-=2)require(reversed.update(flow(i,10000,.001*i)),"out-of-order flow");
    Filter forward;require(forward.start(gyro(0)),"forward start");
    for(uint64_t i=1;i<=20;++i){require(forward.predict(gyro(i,10000,.1)),"forward gyro");if(i%2==0)require(forward.update(flow(i,10000,.001*i)),"forward flow");}
    sameState(reversed.state(),forward.state(),1e-12);
}
void gapsAndSources(){
    Filter f;require(f.start(gyro(0)),"gap start");require(f.predict(gyro(1))&&f.update(flow(1)),"initial flow");
    const double variance=f.state().covariance[0][0];
    for(uint64_t i=2;i<=21;++i)require(f.predict(gyro(i)),"flow dropout inertial prediction");
    require(f.state().accepted_updates==1&&f.state().covariance[0][0]>variance,"dropout not fake measurement");
    require(!f.predict(gyro(30))&&!f.state().valid,"gyro gap fences continuity");
    require(!f.update(flow(30)),"invalid epoch cannot update");
    require(f.start(gyro(30))&&f.state().epoch==2,"explicit relative restart");near(f.state().x[0],0,0,"no integration over gyro gap");
    auto g=gyro(31);g.stream=3;require(!f.predict(g)&&!f.state().valid,"gyro stream restart fenced");
    require(f.start(gyro(0))&&f.predict(gyro(1))&&f.update(flow(1)),"flow source start");
    auto z=flow(2);z.stream=3;require(!f.update(z)&&!f.state().valid,"flow source restart fenced");
    Settings small;small.maximum_nodes=4;Filter bounded(small);require(bounded.start(gyro(0)),"small history start");
    for(uint64_t i=1;i<50;++i)require(bounded.predict(gyro(i)),"small history predict");
    require(bounded.historySize()==4&&!bounded.update(flow(1)),"node bound retires old samples");
    Settings invalid_settings;invalid_settings.acceleration_density=0;Filter invalid(invalid_settings);
    require(!invalid.start(gyro(0))&&!invalid.state().valid,"invalid uncertainty model rejected");
    auto bad_start=gyro(0);bad_start.stream=0;
    require(!bounded.start(bad_start)&&!bounded.state().valid,"failed restart cannot preserve authority");
}
void noiseAndCorrelation(){
    Filter f;require(f.start(gyro(0))&&f.predict(gyro(1)),"noise start");const auto prior=f.state();
    auto z=flow(1);z.noise[0][0]=-1;require(!f.update(z),"negative noise");sameState(prior,f.state());
    z=flow(1);z.cross[0][0]=1;require(!f.update(z),"incompatible cross covariance");sameState(prior,f.state());
    z=flow(1);z.level_body_velocity_mps[0]=std::numeric_limits<double>::quiet_NaN();require(!f.update(z),"NaN velocity");sameState(prior,f.state());
    z=flow(1);z.noise[0][1]=.1;require(!f.update(z),"asymmetric noise");sameState(prior,f.state());
    // Nonzero valid shared covariance must change both gain and posterior.
    z=flow(1);z.noise={{{.0025,0},{0,.0025}}};
    const double p=prior.covariance[2][2],c=.002,r=.0025,s=p+2*c+r;
    for(size_t i=0;i<6;++i)z.cross[i][0]=prior.covariance[i][2]*c/p;
    require(f.update(z),"valid correlation accepted");
    near(f.state().x[2],(p+c)/s*.10,1e-12,"correlated Kalman gain");
    near(f.state().covariance[2][2],p-(p+c)*(p+c)/s,1e-12,"correlated posterior");
    require(positiveSemidefinite(f.state().covariance),"correlated covariance PSD");
    Filter outlier;require(outlier.start(gyro(0)),"outlier start");
    for(uint64_t i=1;i<=50;++i){require(outlier.predict(gyro(i)),"outlier predict");require(outlier.update(flow(i)),"outlier warmup");}
    require(outlier.predict(gyro(51)),"outlier next");const auto before=outlier.state();auto bad=flow(51);bad.level_body_velocity_mps={-.3,-.1};
    require(!outlier.update(bad)&&outlier.reason()=="innovation_rejected","NIS outlier");
    sameState(before,outlier.state());
    require(outlier.update(bad)&&outlier.reason()=="duplicate_flow","rejected input consumed once");sameState(before,outlier.state());
    auto invalid=gyro(52);invalid.yaw_rate_radps=std::numeric_limits<double>::infinity();
    require(!outlier.predict(invalid)&&!outlier.state().valid,"invalid gyro fences");
}
void denseConsiderOracle(const State& prior,const Flow& flow,const State& actual){
    constexpr size_t n=6+kCalibrationSize;
    std::array<std::array<double,n>,n> p{},expected{};
    std::array<std::array<double,n>,2> h{};
    const double c=std::cos(prior.x[4]),s=std::sin(prior.x[4]);
    h[0][2]=h[1][3]=c;h[0][3]=s;h[1][2]=-s;
    h[0][4]=-s*prior.x[2]+c*prior.x[3];h[1][4]=-c*prior.x[2]-s*prior.x[3];
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)p[i][j]=prior.covariance[i][j];
    for(size_t i=0;i<6;++i)for(size_t j=0;j<kCalibrationSize;++j)p[i][j+6]=p[j+6][i]=prior.calibration_cross[i][j];
    for(size_t i=0;i<kCalibrationSize;++i)for(size_t j=0;j<kCalibrationSize;++j)p[i+6][j+6]=prior.calibration_covariance[i][j];
    const std::array<double,2> predicted{c*prior.x[2]+s*prior.x[3],-s*prior.x[2]+c*prior.x[3]};
    for(size_t i=0;i<2;++i)for(size_t j=0;j<kCalibrationSize;++j){
        h[i][j+6]=flow.calibration_jacobian[i][j];
        if(flow.calibration_velocity_model)for(size_t u=0;u<2;++u)
            h[i][j+6]+=flow.calibration_velocity_sensitivity[u][i][j]*(prior.accepted_updates?predicted[u]:flow.level_body_velocity_mps[u]);
    }
    std::array<std::array<double,2>,n> ph{},gain{};Noise innovation=flow.noise;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<2;++j){
        if(i<6)ph[i][j]=flow.cross[i][j];
        for(size_t k=0;k<n;++k)ph[i][j]+=p[i][k]*h[j][k];
    }
    for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j){
        for(size_t k=0;k<n;++k)innovation[i][j]+=h[i][k]*ph[k][j];
        for(size_t k=0;k<6;++k)innovation[i][j]+=flow.cross[k][i]*h[j][k];
    }
    const auto& a=innovation;const double d=a[0][0]*a[1][1]-a[0][1]*a[1][0];
    for(size_t i=0;i<6;++i){gain[i][0]=(ph[i][0]*a[1][1]-ph[i][1]*a[1][0])/d;gain[i][1]=(-ph[i][0]*a[0][1]+ph[i][1]*a[0][0])/d;}
    // Full dense covariance identity, independent of the block Joseph implementation.
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){
        expected[i][j]=p[i][j];
        for(size_t u=0;u<2;++u){
            expected[i][j]-=gain[i][u]*ph[j][u]+ph[i][u]*gain[j][u];
            for(size_t v=0;v<2;++v)expected[i][j]+=gain[i][u]*a[u][v]*gain[j][v];
        }
        const double got=i<6?(j<6?actual.covariance[i][j]:actual.calibration_cross[i][j-6]):
            (j<6?actual.calibration_cross[j][i-6]:actual.calibration_covariance[i-6][j-6]);
        near(got,expected[i][j],1e-12,"dense consider covariance oracle");
    }
}
void consideredCalibration(){
    Settings s;s.calibration_revision=1;s.calibration_covariance[0][0]=.002*.002;
    s.acceleration_density=1e-6;
    auto initial=gyro(0);initial.calibration_revision=1;
    Filter f(s);require(f.start(initial),"consider start");const auto fixed=f.state().calibration_covariance;
    for(uint64_t i=1;i<=1000;++i){
        auto g=gyro(i);g.calibration_revision=1;require(f.predict(g),"consider prediction");
        auto z=flow(i);z.calibration_revision=1;z.calibration_jacobian[0][0]=.7;z.calibration_jacobian[1][0]=.35;
        const auto before=f.state();
        if(!f.update(z))throw std::runtime_error("consider measurement at "+std::to_string(i)+": "+f.reason());
        require(true,"consider measurement");
        require(f.state().calibration_covariance==fixed,"flow cannot learn calibration prior");
        require(jointPositiveSemidefinite(f.state()),"full consider joint PSD");
        if(i==1||i==500||i==1000)denseConsiderOracle(before,z,f.state());
    }
    require(f.state().covariance[2][2]>.99*.7*.7*fixed[0][0],"height uncertainty does not average away");
    require(f.state().calibration_cross[2][0]<0,"nominal height error/true-minus-estimated velocity sign");
    auto duplicate=flow(1000);duplicate.calibration_revision=1;
    duplicate.calibration_jacobian[0][0]=.7;duplicate.calibration_jacobian[1][0]=.35;
    const auto before_duplicate=f.state();require(f.update(duplicate),"consider duplicate consumed once");
    sameState(before_duplicate,f.state());require(before_duplicate.calibration_cross==f.state().calibration_cross,"consider duplicate cross unchanged");
    duplicate.calibration_jacobian[0][0]+=.01;
    require(!f.update(duplicate)&&f.reason()=="reused_flow_identity","changed consider sensitivity is not a duplicate");
    const auto saved=f.state();auto invalid=flow(1001);invalid.calibration_revision=1;
    invalid.calibration_jacobian[0][0]=std::numeric_limits<double>::quiet_NaN();
    require(f.predict(Gyro{1,1002,11010000,0,1,{}}),"invalid input next prediction");
    const auto prior=f.state();require(!f.update(invalid),"nonfinite consider sensitivity rejected");sameState(prior,f.state());
    require(f.state().calibration_cross==prior.calibration_cross,"invalid correction preserves consider cross");
    auto hidden=flow(1001);hidden.calibration_revision=1;
    const double marginal=prior.covariance[2][2];
    const double conditional=marginal-prior.calibration_cross[2][0]*prior.calibration_cross[2][0]/fixed[0][0];
    hidden.cross[2][0]=std::sqrt(hidden.noise[0][0]*(marginal+conditional)/2);
    require(!f.update(hidden),"white-noise cross incompatible with FULL prior rejected");
    sameState(prior,f.state());require(prior.calibration_cross==f.state().calibration_cross,"full-prior rejection transactional");
    auto changed=flow(1001);changed.calibration_revision=2;
    require(!f.update(changed)&&!f.state().valid&&f.reason()=="calibration_reference_changed","mount/revision change fences epoch");
    require(f.start(initial)&&f.state().calibration_covariance==fixed,"restart retains declared prior, not learned calibration");
    auto g=gyro(1);g.calibration_revision=2;
    require(!f.predict(g)&&f.reason()=="calibration_reference_changed","gyro revision change fences epoch");
    // Persistent tilt-rate error grows as t^2, not as independent per-tick noise.
    Settings tilt;tilt.calibration_revision=1;tilt.calibration_covariance[7][7]=.002*.002;
    Filter tilted(tilt),reference;
    require(tilted.start(initial)&&reference.start(gyro(0)),"tilt reference start");
    for(uint64_t i=1;i<=200;++i){
        auto input=gyro(i);input.calibration_revision=1;input.calibration_jacobian[7]=.1;
        require(tilted.predict(input)&&reference.predict(gyro(i)),"tilt rate propagation");
    }
    near(tilted.state().covariance[4][4]-reference.state().covariance[4][4],4*.1*.1*tilt.calibration_covariance[7][7],1e-12,"persistent tilt quadratic yaw variance");
    near(tilted.state().calibration_cross[4][7],-2*.1*tilt.calibration_covariance[7][7],1e-12,"persistent tilt cross sign");
    // Full covariance validation catches defects hidden in either marginal.
    auto corrupt=saved;corrupt.calibration_cross[0][0]=1;
    require(!jointPositiveSemidefinite(corrupt),"incompatible joint consider covariance rejected");
    Settings bad=s;bad.calibration_revision=0;require(!Filter(bad).start(gyro(0)),"persistent prior requires revision");
    bad=s;bad.calibration_covariance[0][1]=1;require(!Filter(bad).start(initial),"asymmetric calibration prior rejected");
    Filter oracle(s);require(oracle.start(initial),"shared white/consider oracle start");
    auto predicted=gyro(1);predicted.calibration_revision=1;require(oracle.predict(predicted),"shared white/consider oracle prediction");
    auto observed=flow(1);observed.calibration_revision=1;observed.calibration_jacobian[0][0]=.7;
    observed.cross[4][0]=1e-7;const auto oracle_prior=oracle.state();
    require(oracle.update(observed),"shared white/consider oracle update");denseConsiderOracle(oracle_prior,observed,oracle.state());
    predicted=gyro(2);predicted.calibration_revision=1;require(oracle.predict(predicted),"affine consider oracle prediction");
    observed=flow(2);observed.calibration_revision=1;observed.calibration_velocity_model=true;
    observed.calibration_velocity_sensitivity[0][0][0]=5;
    observed.calibration_velocity_sensitivity[1][1][0]=5;
    const auto affine_prior=oracle.state();require(oracle.update(observed),"affine consider update");
    denseConsiderOracle(affine_prior,observed,oracle.state());
    // Validation is invariant under row order even for nearly dependent states.
    Covariance rank_one{};const Vector direction{1e-7,.1,.2,.3,.4,.5};
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)rank_one[i][j]=direction[i]*direction[j];
    require(positiveSemidefinite(rank_one),"pivoted covariance handles tiny leading variance");
    std::swap(rank_one[0],rank_one[5]);for(auto& row:rank_one)std::swap(row[0],row[5]);
    require(positiveSemidefinite(rank_one),"PSD invariant under state permutation");
    rank_one[0][0]=-.01;require(!positiveSemidefinite(rank_one),"pivoting cannot repair negative variance");
}
void noisySeeds(){
    for(unsigned seed=0;seed<32;++seed){
        std::mt19937 generator(seed);std::normal_distribution<double> noise(0,.005);Filter f;
        require(f.start(gyro(0)),"seed start");
        for(uint64_t i=1;i<=200;++i){
            require(f.predict(gyro(i,10000,.15)),"seed prediction");
            if(i%2==0){auto z=flow(i,10000,.0015*i);z.level_body_velocity_mps[0]+=noise(generator);z.level_body_velocity_mps[1]+=noise(generator);require(f.update(z),"seed measurement");}
            require(f.state().valid&&positiveSemidefinite(f.state().covariance),"seed finite PSD");
        }
        near(f.state().x[0],.198,.015,"noisy relative x");near(f.state().x[1],.099,.015,"noisy relative y");
    }
}
}
int main(){
    try{
        straightAndCadence();rotationAndGauge();delayAndIdentity();gapsAndSources();noiseAndCorrelation();consideredCalibration();noisySeeds();
        const auto state=run(10000,.2);
        std::cout<<"{\"status\":\"passed\",\"scope\":\"test_local_planar_exact_acquisition\",\"control_qualified\":false,\"navigation_promoted\":false,\"checks\":"<<checks
                 <<",\"noise_seeds\":32,\"relative_x_m\":"<<state.x[0]<<",\"relative_y_m\":"<<state.x[1]
                 <<",\"relative_yaw_rad\":"<<state.x[4]<<",\"position_x_variance\":"<<state.covariance[0][0]<<"}\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}
}

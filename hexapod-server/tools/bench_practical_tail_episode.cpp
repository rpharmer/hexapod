#include "support/practical_tail_episode.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include "support/practical_body_flow_worker.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string_view>

namespace t=practical_local::tail;
namespace a=practical_local::body_flow::async;
namespace b=practical_local::body_flow;
namespace m=practical_local::multirate;
namespace j=practical_local::joint;
namespace s=j::synthetic;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
double lower(unsigned covered,unsigned n){const double z=1.6448536269514722,p=double(covered)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);}
struct Episode {
    double score{},gaussian_radius_squared{},height_squared{},velocity_squared{};
    uint64_t queries{},available{},score_us{};bool height_covered{},velocity_covered{};
    std::vector<double> height_errors,velocity_errors;
};
Episode episode(unsigned regime,uint64_t seed,const t::Density& shape,uint64_t selected_tick=5700,bool collect_tails=false){
    if(selected_tick<400||selected_tick>6000)throw std::runtime_error("query outside declared post-warmup episode");
    s::Parameters settings;settings.height_center_m=.165+.015*regime;settings.height_amplitude_m=.005;settings.height_hz=.75;
    settings.yaw_rate=.14+.03*regime;settings.velocity_scale=.8;settings.reversal_begin_s=1.4;settings.acceleration_m_s2=.4;
    settings.segments_straight=settings.segments_other=4;settings.camera_yaw=-.18;
    const auto geometry=s::packet(0,regime,settings);a::Model model;model.camera_x=geometry.camera_x;model.camera_y=geometry.camera_y;
    std::mt19937_64 rng(seed);std::normal_distribution<double> normal;
    const auto unit=[&](){return (double(rng()>>11)+.5)*0x1p-53;};
    const auto draw=[&](){
        if(regime==0)return (unit()-.5)*std::sqrt(12.);
        if(regime==1){const double u=unit()-.5;return -std::copysign(1.,u)*std::log1p(-2*std::abs(u))/std::sqrt(2.);}
        return normal(rng)*(unit()<.05?std::sqrt(15.25):.5);
    };
    const double range_bias=.007071067811865476*draw(),acceleration_bias=.05*draw();
    for(size_t i=0;i<2;++i)model.common_mean[b::ScaleX+i]+=.005*draw();
    for(size_t i=0;i<3;++i)model.common_mean[b::CameraX+i]+=.001*draw();
    std::array<double,6> persistent_context{};for(double& value:persistent_context)value=draw();
    struct Delivery {a::Input input;uint64_t host{};};std::vector<Delivery> deliveries;
    for(uint64_t k=0;k<=600;++k){
        const uint64_t time=1000000+k*10000;const double seconds=double(k)*.01,w=6.2831853071795864769*settings.height_hz;
        a::Input imu;imu.height={m::Kind::Acceleration,k+1,1,time,-settings.height_amplitude_m*w*w*std::sin(w*seconds)+acceleration_bias+.1*draw()};
        deliveries.push_back({imu,time+2000});
        if(k%10==0){a::Input range;range.height={m::Kind::Range,k/10+1,1,time,s::truth(seconds,regime,settings).h+range_bias+.007071067811865476*draw()};
            deliveries.push_back({range,time+8000+uint64_t(rng()%4001)});}
    }
    for(uint64_t k=0;k<300;++k){
        const auto raw=s::packet(k,regime,settings);a::Input input;input.kind=a::Kind::FlowExposure;auto& flow=input.flow;
        flow.sequence=k+1;flow.epoch=1;flow.exposure_end_us=1000000+(k+1)*20000;flow.count=4;
        flow.image={raw.mean[j::FlowX]+.02*draw(),raw.mean[j::FlowY]+.02*draw()};
        const auto midpoint=s::truth(double(flow.exposure_end_us-1010000)*1e-6,regime,settings);
        for(size_t q=0;q<4;++q){const uint64_t time=flow.exposure_end_us-20000+q*5000+2500;
            const auto truth=s::truth(double(time-1000000)*1e-6,regime,settings);auto& context=flow.segments[q];
            context.mean={truth.r,truth.p,truth.yaw-midpoint.yaw,truth.gyro[0],truth.gyro[1],truth.gyro[2]};
            for(size_t i=0;i<6;++i){const double sd=i<2?.002:i==2?.003:.004;
                context.mean[i]+=sd*(std::sqrt(.7)*persistent_context[i]+std::sqrt(.3)*draw());}
            context.duration_us=5000;context.oldest_input_us=time-2000;
        }
        deliveries.push_back({input,flow.exposure_end_us+1000+uint64_t(rng()%3001)});
    }
    std::stable_sort(deliveries.begin(),deliveries.end(),[](const auto& x,const auto& y){return x.host<y.host;});
    uint64_t clock_us=1000000;server_shadow::WorkerClock clock{&clock_us,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    a::Processor processor(model,clock);size_t cursor=0;a::Payload cached{};Episode out;bool scored=false;
    for(uint64_t tick=0;tick<=6000;++tick){const uint64_t host=1000000+tick*1000;
        while(cursor<deliveries.size()&&deliveries[cursor].host<=host){clock_us=deliveries[cursor].host;
            const auto result=processor.process(deliveries[cursor].input,clock_us,{});
            if(!result.accepted||!result.computed)throw std::runtime_error("episode input rejected: no run discard/redraw");
            cached=result.value;++cursor;
        }
        if(tick<400)continue;++out.queries;
        const bool fresh=cached.available&&cached.oldest_fast_us&&host>=cached.oldest_fast_us&&host-cached.oldest_fast_us<=50000&&
            cached.oldest_range_us&&host>=cached.oldest_range_us&&host-cached.oldest_range_us<=150000;
        if(!fresh){if(tick==selected_tick)throw std::runtime_error("scored exposure unavailable: no run discard/redraw");continue;}
        ++out.available;const auto truth=s::truth(double(cached.time_us-1000000)*1e-6,regime,settings);
        const double cy=std::cos(truth.yaw),sy=std::sin(truth.yaw);
        const j::Vector error{cached.mean[0]-truth.h,cached.mean[1]-cy*truth.velocity[0]-sy*truth.velocity[1],cached.mean[2]+sy*truth.velocity[0]-cy*truth.velocity[1]};
        out.height_squared+=error[0]*error[0];out.velocity_squared+=error[1]*error[1]+error[2]*error[2];
        if(collect_tails){out.height_errors.push_back(std::abs(error[0]));out.velocity_errors.push_back(std::hypot(error[1],error[2]));}
        if(tick==selected_tick){
            const auto start=now();const auto score=t::episodeScore(shape,error,cached.covariance);out.score_us=now()-start;
            const auto z=t::standardizedError(error,cached.covariance);if(!score||!z)throw std::runtime_error("episode score unavailable");
            out.score=*score;for(double value:*z)out.gaussian_radius_squared+=value*value;scored=true;
            out.height_covered=std::abs(error[0])<=1.959963984540054*std::sqrt(cached.covariance[0][0]);
            const auto& c=cached.covariance;const double det=c[1][1]*c[2][2]-c[1][2]*c[2][1];
            if(!(det>0))throw std::runtime_error("marginal covariance singular");
            out.velocity_covered=(c[2][2]*error[1]*error[1]-2*c[1][2]*error[1]*error[2]+c[1][1]*error[2]*error[2])/det<=5.991464547107979;
        }
    }
    if(!scored||!out.available)throw std::runtime_error("episode incomplete");return out;
}
uint64_t selectedTick(uint64_t seed,bool random_time){
    if(!random_time)return 5700;
    std::mt19937_64 timing(seed^0x7157494d45534c49ULL);return std::uniform_int_distribution<uint64_t>(400,6000)(timing);
}
bool run(unsigned regime,const t::Density& shape,bool random_time){
    const auto begin=now();std::vector<double> calibration;calibration.reserve(256);
    const uint64_t calibration_base=random_time?10800000000ULL:8600000000ULL,evaluation_base=random_time?11800000000ULL:9600000000ULL;
    for(unsigned k=0;k<256;++k){const uint64_t seed=calibration_base+regime*10000+k;
        calibration.push_back(episode(regime,seed,shape,selectedTick(seed,random_time)).score);}
    const t::CalibrationContext context{0x455049534f4445ULL+regime+100*unsigned(random_time),1+regime,1,true};const auto region=t::calibrate(shape,calibration,context);
    if(!region.available||region.rank!=245)throw std::runtime_error("episode calibration unavailable");
    unsigned original=0,covered=0,density_only=0,gaussian_only=0;uint64_t queries=0,available=0;double hs=0,vs=0;
    std::vector<uint64_t> score_cost;
    std::array<unsigned,6> bin_count{},bin_covered{};
    for(unsigned k=0;k<512;++k){const uint64_t seed=evaluation_base+regime*10000+k,query_tick=selectedTick(seed,random_time);
        const auto result=episode(regime,seed,shape,query_tick);
        const bool old=result.gaussian_radius_squared<=7.814727903251179,new_region=result.score<=region.score_threshold;
        const size_t bin=(query_tick-400)*6/5601;++bin_count[bin];bin_covered[bin]+=new_region;
        original+=old;covered+=new_region;density_only+=new_region&&!old;gaussian_only+=old&&!new_region;
        queries+=result.queries;available+=result.available;hs+=result.height_squared;vs+=result.velocity_squared;score_cost.push_back(result.score_us);
    }
    std::sort(score_cost.begin(),score_cost.end());const double av=double(available)/queries;
    std::cout<<std::setprecision(12)<<"{\"role\":\""<<(random_time?"random_time_episode_tail_development":"independent_episode_tail_development")<<"\",\"regime\":"<<regime
        <<",\"calibration_runs\":256,\"evaluation_runs\":512,\"calibration_rank\":"<<region.rank<<",\"score_threshold\":"<<region.score_threshold
        <<",\"old_gaussian_covered\":"<<original<<",\"density_region_covered\":"<<covered<<",\"old_gaussian_coverage\":"<<double(original)/512
        <<",\"density_region_coverage\":"<<double(covered)/512<<",\"coverage_lower\":"<<lower(covered,512)<<",\"density_only\":"<<density_only
        <<",\"gaussian_only\":"<<gaussian_only<<",\"height_rmse_m\":"<<std::sqrt(hs/available)<<",\"velocity_rmse_mps\":"<<std::sqrt(vs/available)
        <<",\"continuous_availability\":"<<av<<",\"post_startup_queries\":"<<queries<<",\"score_p99_us\":"<<score_cost[506]
        <<",\"elapsed_us\":"<<now()-begin<<",\"random_query_time\":"<<(random_time?"true":"false")<<",\"time_bins\":[";
    for(size_t k=0;k<6;++k){if(k)std::cout<<',';std::cout<<"{\"count\":"<<bin_count[k]<<",\"covered\":"<<bin_covered[k]<<'}';}
    std::cout<<"],\"history_likelihood_claimed\":false,\"new_region_not_old_interval_repair\":true"
        <<",\"native_coverage_claimed\":false,\"software_admission_passed\":false,\"uncertainty_qualified\":false,\"control_authority\":false}"<<std::endl;
    return lower(covered,512)>=.90&&av>=.95&&std::sqrt(hs/available)<=.01&&std::sqrt(vs/available)<=.03;
}
// New, explicitly frozen representation. These rounded thresholds come from
// the independent random-time calibration split, NOT its evaluation outcomes.
// Old Gaussian intervals and the failed 2026-10-22 score remain unchanged.
bool frozen(unsigned regime,const t::Density& shape){
    constexpr std::array<double,3> thresholds{9.34590014105,8.69951429135,7.61723304966};
    unsigned hc=0,vc=0,jc=0,old_jc=0;uint64_t queries=0,available=0;double hs=0,vs=0;
    std::vector<double> he,ve;
    for(unsigned trial=0;trial<200;++trial){const uint64_t seed=13800000000ULL+regime*10000+trial;
        const auto result=episode(regime,seed,shape,selectedTick(seed,true),true);
        hc+=result.height_covered;vc+=result.velocity_covered;jc+=result.score<=thresholds[regime];
        old_jc+=result.gaussian_radius_squared<=7.814727903251179;
        queries+=result.queries;available+=result.available;hs+=result.height_squared;vs+=result.velocity_squared;
        he.insert(he.end(),result.height_errors.begin(),result.height_errors.end());ve.insert(ve.end(),result.velocity_errors.begin(),result.velocity_errors.end());
    }
    if(!available)throw std::runtime_error("no frozen observations");
    std::sort(he.begin(),he.end());std::sort(ve.begin(),ve.end());
    const double hr=std::sqrt(hs/available),vr=std::sqrt(vs/available),hp=he[size_t(std::ceil(.95*he.size()))-1],vp=ve[size_t(std::ceil(.95*ve.size()))-1];
    const double hl=lower(hc,200),vl=lower(vc,200),jl=lower(jc,200),av=double(available)/queries;
    const bool pass=hr<=.01&&hp<=.02&&vr<=.03&&vp<=.06&&hl>=.90&&vl>=.90&&jl>=.90&&av>=.95;
    std::cout<<std::setprecision(12)<<"{\"role\":\"frozen_calibrated_density_region_software_comparison\",\"regime\":"<<regime
        <<",\"trials\":200,\"calibration_runs\":256,\"calibration_rank\":245,\"score_threshold\":"<<thresholds[regime]
        <<",\"height_covered\":"<<hc<<",\"velocity_covered\":"<<vc<<",\"joint_covered\":"<<jc<<",\"old_gaussian_joint_covered\":"<<old_jc
        <<",\"height_coverage_lower\":"<<hl<<",\"velocity_coverage_lower\":"<<vl<<",\"joint_coverage_lower\":"<<jl
        <<",\"height_rmse_m\":"<<hr<<",\"height_p95_m\":"<<hp<<",\"velocity_rmse_mps\":"<<vr<<",\"velocity_p95_mps\":"<<vp
        <<",\"continuous_observation_availability\":"<<av<<",\"post_startup_queries\":"<<queries
        <<",\"metric_gates_passed\":"<<(pass?"true":"false")<<",\"new_region_not_old_interval_repair\":true"
        <<",\"whole_path_or_native_or_conditional_coverage_claimed\":false,\"software_admission_passed\":false,\"uncertainty_qualified\":false,\"control_authority\":false}"<<std::endl;
    return pass;
}
}
int main(int argc,char** argv){
    if(argc!=2||(std::string_view(argv[1])!="--run-episode-development"&&std::string_view(argv[1])!="--run-time-marginal-development"&&std::string_view(argv[1])!="--self-test"&&std::string_view(argv[1])!="--score-frozen")){
        std::cerr<<"Explicit offline development flag or --self-test required. No physical inputs or held-out scoring.\n";return 2;}
    try{const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);
        const auto law=t::standardizedLaw(reference);if(!law)throw std::runtime_error("reference standardization failed");
        const t::Density shape(*law);if(!shape.valid()||shape.storedComponents()!=32768)throw std::runtime_error("complete scoring shape unavailable");
        if(std::string_view(argv[1])=="--self-test"){
            for(unsigned r=0;r<3;++r){const uint64_t seed=12345000000ULL+r,tick=selectedTick(seed,true);
                const auto first=episode(r,seed,shape,tick,true),second=episode(r,seed,shape,tick,true);
                if(first.score!=second.score||first.gaussian_radius_squared!=second.gaussian_radius_squared||first.height_squared!=second.height_squared||
                   first.velocity_squared!=second.velocity_squared||first.queries!=second.queries||first.available!=second.available||first.available!=first.queries||
                   first.height_covered!=second.height_covered||first.velocity_covered!=second.velocity_covered||
                   first.height_errors!=second.height_errors||first.velocity_errors!=second.velocity_errors)
                    throw std::runtime_error("mechanical chronological replay or availability changed");
            }
            std::cout<<"practical_tail_episode_replay profiles=3 identical_runs=6 all_available=true admission_scored=false\n";return 0;
        }
        if(std::string_view(argv[1])=="--score-frozen"){
            bool pass=true;for(unsigned r=0;r<3;++r)pass=frozen(r,shape)&&pass;
            std::cout<<"{\"all_metric_gates_passed\":"<<(pass?"true":"false")<<",\"software_admission_passed\":false,\"uncertainty_qualified\":false,\"control_authority\":false}\n";return pass?0:1;
        }
        bool pass=true;const bool random_time=std::string_view(argv[1])=="--run-time-marginal-development";
        for(unsigned r=0;r<3;++r)pass=run(r,shape,random_time)&&pass;return pass?0:1;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

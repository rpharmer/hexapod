#include "support/relative_navigation_shared_coverage.hpp"
#include <nlohmann/json.hpp>
#include <charconv>
#include <iostream>

namespace sc=test_local::relative_navigation::shared_coverage;
namespace cl=test_local::relative_navigation::conditional_likelihood;
using json=nlohmann::json;
namespace {
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
std::vector<uint64_t> words(const sc::Fixture& f,unsigned frames) {
    check(f.truth.size()>frames&&f.true_knots.size()>frames&&f.records.size()>=frames,"prefix fixture dimensions invalid");
    std::vector<uint64_t> out;
    const auto real=[&](double x){check(std::isfinite(x),"nonfinite prefix field");out.push_back(std::bit_cast<uint64_t>(x));};
    for(unsigned i=0;i<=frames;++i) {
        for(double x:f.truth[i])real(x);
        const auto& k=f.true_knots[i];
        for(uint64_t x:{k.stream,k.sequence,k.acquisition_us,k.calibration_revision,uint64_t(k.acquisition_qualified),uint64_t(k.mount.configured)})out.push_back(x);
        for(double x:{k.roll,k.pitch,k.height_m,k.vertical_velocity_mps,k.body_gyro.x,k.body_gyro.y,k.body_gyro.z,
                      k.known_world_acceleration.x,k.known_world_acceleration.y,k.known_world_acceleration.z})real(x);
        for(const auto& v:{k.mount.position_m,k.mount.x,k.mount.y})for(double x:v)real(x);
    }
    for(unsigned i=0;i<frames;++i) {
        const auto& r=f.records[i];const auto& p=r.packet;
        for(uint64_t x:{p.stream,p.sequence,p.start_us,p.end_us,p.arrival_us,p.calibration_revision,
            uint64_t(p.interval_qualified),uint64_t(p.independent_camera_noise),uint64_t(r.evidence),
            uint64_t(r.exogenous_missing_qualified),uint64_t(r.guard_rejected)})out.push_back(x);
        for(double x:p.mean_rate)real(x);
        for(const auto& row:p.camera_noise)for(double x:row)real(x);
    }
    return out;
}
json audit(uint64_t seed,bool missing) {
    const auto profile=missing?sc::Profile::StochasticDriftGaps:sc::Profile::StochasticDrift;
    const auto full=sc::generate(64,seed,profile);json prefixes=json::array();
    for(unsigned frames:{4U,8U,16U}) {
        const auto short_fixture=sc::generate(frames,seed,profile);
        const auto a=words(full,frames),b=words(short_fixture,frames);
        check(a==b,"short fixture is not the bitwise original prefix");
        uint64_t all=14695981039346656037ULL,stimulus=all;
        for(uint64_t w:b)sc::hashWord(all,w);
        sc::hashFixture(stimulus,short_fixture);
        prefixes.push_back({{"steps",frames},{"identity_words",b.size()},{"all_field_fnv1a64",std::to_string(all)},
            {"stimulus_fnv1a64",std::to_string(stimulus)},{"bitwise_equal",true}});
    }
    return {{"schema_version",1},{"case","stochastic_prefix_bitwise_identity"},{"seed",seed},{"profile",missing?"missing":"drift"},
        {"original_steps",64},{"prefixes",prefixes},{"all_fields_including_noise_mount_signed_zero",true},
        {"sampling_performed",false},{"fingerprint_is_authentication",false}};
}
void contracts() {
    for(bool missing:{false,true})for(uint64_t seed:{uint64_t(990902),UINT64_MAX})check(audit(seed,missing).at("prefixes").size()==3,"all declared checkpoints audited");
    const auto original=sc::generate(64,990902,sc::Profile::StochasticDrift);
    for(unsigned mutation=0;mutation<8;++mutation) {
        auto changed=original;
        if(mutation==0)changed.truth[0][0]=-0.;
        if(mutation==1)changed.records[0].packet.arrival_us++;
        if(mutation==2)changed.records[0].packet.camera_noise[0][0]+=1e-9;
        if(mutation==3)changed.true_knots[0].mount.x[0]+=1e-8;
        if(mutation==4)changed.records[0].evidence=cl::Evidence::ExogenousMissing;
        if(mutation==5)changed.true_knots[1].body_gyro.x+=1e-8;
        if(mutation==6)changed.records[0].packet.mean_rate[0]+=1e-8;
        if(mutation==7)changed.records[0].guard_rejected=true;
        check(words(original,4)!=words(changed,4),"changed physical/raw/noise/identity or signed-zero prefix rejected");
    }
    std::cout<<json{{"case","stochastic_prefix_identity_contracts"},{"checks",checks},{"passed",true},{"qualified",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv) {
    try {
        if(argc==1){contracts();return 0;}
        check(argc==5&&std::string(argv[1])=="--seed"&&std::string(argv[3])=="--profile","usage: test_relative_navigation_prefix_identity --seed uint64 --profile drift|missing");
        uint64_t seed{};const std::string value=argv[2],profile=argv[4];const auto [end,error]=std::from_chars(value.data(),value.data()+value.size(),seed);
        check(error==std::errc{}&&end==value.data()+value.size(),"unsigned seed required");check(profile=="drift"||profile=="missing","prefix profile invalid");
        std::cout<<audit(seed,profile=="missing").dump()<<'\n';return 0;
    }catch(const std::exception& error){std::cerr<<"prefix identity failed: "<<error.what()<<'\n';return 1;}
}

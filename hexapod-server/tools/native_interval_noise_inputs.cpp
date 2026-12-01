#include "../tests/support/native_acquisition_noise_probe.hpp"
#include "support/practical_probabilistic_json.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using J=nlohmann::json;
int main(int argc,char** argv){try{
    if(argc!=4)throw std::runtime_error("usage: native_interval_noise_inputs INPUTS.json nominal|twice_variance_range|persistent_shared_errors|combined SEED");
    using N=NativeAcquisitionNoiseProbe;N::Regime regime;
    const std::string name=argv[2];
    if(name=="nominal")regime=N::Regime::Nominal;
    else if(name=="twice_variance_range")regime=N::Regime::TwiceVarianceRange;
    else if(name=="persistent_shared_errors")regime=N::Regime::PersistentShared;
    else if(name=="combined")regime=N::Regime::Combined;
    else throw std::runtime_error("unknown native noise regime");
    const std::string seed_text=argv[3];if(seed_text.empty()||seed_text.find_first_not_of("0123456789")!=std::string::npos)
        throw std::runtime_error("unsigned explicit seed required");
    const uint64_t seed=std::stoull(seed_text);if(!seed)throw std::runtime_error("nonzero seed required");
    std::ifstream in(argv[1],std::ios::ate);if(!in||in.tellg()<0||in.tellg()>8*1024*1024)throw std::runtime_error("native input path/size");
    in.seekg(0);const std::string bytes((std::istreambuf_iterator<char>(in)),{});
    auto j=practical_probabilistic::parse_message(bytes.c_str());
    if(j.size()!=12||j.at("schema")!="practical-interval-development-v1"||j.at("gravity_mps2")!=9.81||
       j.at("profile_id")!="world_mean_imu_endpoint_body_reconstruction_v1"||j.at("epoch")!=1||j.at("events").size()>4096)
        throw std::runtime_error("native input scope");
    for(const char* key:{"schema","profile_id","frame","epoch","trial","start_us","gravity_mps2","camera_m","sonar_m","model","events","queries_us"})
        if(!j.contains(key))throw std::runtime_error("missing native input field");
    for(auto& row:j.at("events")){
        if(row.size()!=7||row.at("epoch")!=1)throw std::runtime_error("native event schema");
        for(const char* key:{"kind","sequence","epoch","acquired_start_us","acquired_end_us","delivered_us","values"})
            if(!row.contains(key))throw std::runtime_error("missing native event field");
        probabilistic_observer::Message m;m.epoch=1;auto& e=m.event;const std::string kind=row.at("kind");
        if(kind=="imu")e.kind=probabilistic_observer::Kind::Imu;
        else if(kind=="range")e.kind=probabilistic_observer::Kind::Range;
        else if(kind=="flow")e.kind=probabilistic_observer::Kind::Flow;
        else throw std::runtime_error("unknown native event");
        if(!row.at("sequence").is_number_unsigned()||row.at("sequence").get<uint64_t>()==0)throw std::runtime_error("native sequence type");
        e.sequence=row.at("sequence").get<uint64_t>();const size_t n=e.kind==probabilistic_observer::Kind::Imu?9:e.kind==probabilistic_observer::Kind::Range?1:2;
        if(row.at("values").size()!=n)throw std::runtime_error("native event dimensions");
        for(size_t i=0;i<n;++i){e.values[i]=row.at("values").at(i).get<double>();if(!std::isfinite(e.values[i]))throw std::runtime_error("nonfinite native value");}
        const auto noisy=N::perturb(m,regime,seed);
        for(size_t i=0;i<n;++i)row["values"][i]=noisy.event.values[i];
    }
    j["trial"]=j.at("trial").get<std::string>()+"/"+name+"/"+seed_text;
    std::cout<<j.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}

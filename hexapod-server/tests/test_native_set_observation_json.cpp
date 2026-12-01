#include "support/native_set_observation_fixture.hpp"
#include "native_set_observation_json.hpp"
#include "native_set_observation_parse.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

namespace n=hexapod::native_set_observation;using Json=nlohmann::json;
namespace {unsigned checks{};void check(bool x,const char* why){++checks;if(!x)throw std::runtime_error(why);}
struct Comma final:std::numpunct<char>{char do_decimal_point()const override{return ',';}};
struct RestoreLocale {std::locale original=std::locale();~RestoreLocale(){std::locale::global(original);}};
}
int main(){try{
    auto o=native_set_test::fixture();auto text=n::serialize(o,1000000);check(bool(text),"valid fragment rejected");const auto j=Json::parse(*text);
    const auto parsed=n::parseObservation(*text);check(bool(parsed)&&parsed->context.clock_domain==o.context.clock_domain&&parsed->vertical->analysis_us==o.vertical->analysis_us&&parsed->planar->earliest_start_us==o.planar->earliest_start_us,"typed roundtrip changed source clock/time semantics");
    check(j["role"]=="observed"&&j["active_estimate"]==false&&j["native_qualified"]==false&&j["uncertainty_qualified"]==false&&j["control_authority"]==false,"wire gained authority");
    check(j["context"]["frame"]=="reviewed_local_gravity_aligned","frame relabelled as world/body heading");
    check(j["height_observation"]["meaning"]=="range_interval_height_enclosure"&&j["vertical_state"]["meaning"]=="analysis_time_vertical_state"&&j["planar_exposure"]["meaning"]=="whole_exposure_mean_velocity_enclosure","distinct output times merged");
    check(j["height_observation"]["height_m"][0].get<double>()==o.height->height_m.lower&&j["planar_exposure"]["mean_velocity_mps"][0][1].get<double>()==o.planar->mean_velocity_mps[0].upper,"numeric roundtrip changed enclosures");
    check(j["vertical_state"]["analysis_us"]==o.evaluated_us&&j["planar_exposure"]["earliest_start_us"]==o.planar->earliest_start_us,"source times relabelled");
    check(j["planar_exposure"]["support"][0]["sequence"]==12&&j["planar_exposure"]["support"][3]["integration_us"]==20000,"source identity/exposure lost");
    check(j["planar_exposure"]["support"][0]["stream"].get<std::string>().size()==32&&j["context"]["model_sha256"][0].get<std::string>().size()==64,"identifier/hash shape lost");
    check(!j.contains("covariance")&&!j["vertical_state"].contains("mean")&&!j["planar_exposure"].contains("confidence"),"outer enclosure turned into posterior");
    check(!n::serialize(o,1015000),"expired exposure serialized as ready");
    o.planar.reset();o.reasons[2]=n::Reason::Stale;text=n::serialize(o,1015000);check(bool(text),"flow expiry suppressed independent outputs");
    const auto expired=Json::parse(*text);check(expired["planar_exposure"].is_null()&&expired["planar_reason"]=="stale"&&!expired["height_observation"].is_null(),"unavailable flow retained stale values");
    o=native_set_test::fixture();o.vertical->speed_mps.upper=std::numeric_limits<double>::infinity();check(!n::serialize(o,1000000),"non-finite payload silently serialized as null");
    n::Snapshot empty;empty.sampled_us=1000000;const auto disabled=Json::parse(*n::serialize(empty,1000000));
    check(disabled["height_observation"].is_null()&&disabled["vertical_state"].is_null()&&disabled["planar_exposure"].is_null()&&disabled["height_reason"]=="disabled","default-off fragment fabricated observations");
    {RestoreLocale restore;std::locale::global(std::locale(std::locale::classic(),new Comma));
        o=native_set_test::fixture();const auto independent=Json::parse(*n::serialize(o,1000000));check(independent["height_observation"]["height_m"][0].get<double>()==o.height->height_m.lower,"host locale corrupted JSON numbers");}
    check(text->size()<16384,"unbounded observation fragment");
    const auto rejected=[&](auto mutate){auto bad=j;mutate(bad);check(!n::parseObservation(bad.dump()),"malformed or authority-changing fragment accepted");};
    for(const auto flag:{"active_estimate","native_qualified","uncertainty_qualified","control_authority"})rejected([&](auto& bad){bad[flag]=true;});
    rejected([](auto& bad){bad["schema_version"]=2;});
    rejected([](auto& bad){bad["sampled_us"]=1000000.0;});
    rejected([](auto& bad){bad["completed_us"]=true;});
    rejected([](auto& bad){bad["context"]["source_epoch"]=3.0;});
    rejected([](auto& bad){bad["context"]["frame"]="world";});
    rejected([](auto& bad){bad["height_observation"]["meaning"]="current_height";});
    rejected([](auto& bad){bad["vertical_state"]["analysis_us"]=1000000;});
    rejected([](auto& bad){bad["planar_exposure"]["earliest_start_us"]=964001;});
    rejected([](auto& bad){bad["planar_exposure"]["mean_velocity_mps"][0][0]=1.0;});
    rejected([](auto& bad){bad["height_reason"]="stale";});
    rejected([](auto& bad){bad["height_observation"]=nullptr;});
    rejected([](auto& bad){bad["covariance"]={1,0,1};});
    rejected([](auto& bad){bad["context"]["model_sha256"][0]="bad";});
    const auto canonical=*n::serialize(native_set_test::fixture(),1000000);
    auto duplicate=canonical;duplicate.insert(1,"\"schema_version\":1,");check(!n::parseObservation(duplicate),"duplicate root key silently overwritten");
    duplicate=canonical;duplicate.insert(duplicate.find("\"source_epoch\":"),"\"source_epoch\":3,");check(!n::parseObservation(duplicate),"duplicate nested key silently overwritten");
    check(!n::parseObservation(canonical+std::string(16384,' ')),"oversized fragment accepted");
    check(!n::parseObservation(std::string(30,'[')+"{}"+std::string(30,']')),"excessive nesting accepted");
    check(!n::parseObservation("{\"schema_version\":NaN}"),"non-JSON numeric token accepted");
    check(!n::parseObservation(canonical+std::string(1,'\0')+"ignored"),"embedded NUL concealed trailing input");
    std::mt19937 random(0x534554);unsigned accepted=0,rejected_count=0;
    for(unsigned trial=0;trial<3000;++trial){auto mutated=canonical;
        for(unsigned operation=0;operation<1+trial%3;++operation){const size_t at=random()%mutated.size();
            if(operation%3==0)mutated[at]=char(random()%256);
            else if(operation%3==1)mutated.erase(at,1);
            else mutated.insert(at,1,char(random()%256));}
        const auto value=n::parseObservation(mutated);
        if(value){++accepted;check(n::validAt(*value,value->sampled_us)&&!value->control_authority&&!value->native_qualified&&!value->uncertainty_qualified,"mutation bypassed typed invariants");}
        else ++rejected_count;
    }
    check(rejected_count>0&&accepted>0,"mutation screen did not exercise both parser paths");
    std::cout<<"native_set_observation_json checks="<<checks<<" unwired=true authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

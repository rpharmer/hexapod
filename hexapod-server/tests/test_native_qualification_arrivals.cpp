#include "support/native_qualification_adapter.hpp"
#include <iostream>

namespace f=native_qualification;namespace n=practical_native;
int main(){try{unsigned checks=0;
    for(bool expanded:{false,true})for(unsigned regime=0;regime<4;++regime){const f::Scenario scenario(202,regime%2,regime>=2,expanded);const auto model=f::candidate(scenario.wide,expanded);
        auto first=f::events(scenario,100),second=first;
        for(auto& event:second)if(!event.query)event.arrival=event.nominal_end+(expanded?8000:2000)-(event.arrival-event.nominal_end);
        std::stable_sort(second.begin(),second.end(),[](const auto& a,const auto& b){return a.arrival<b.arrival;});
        const auto run=[&](const std::vector<f::Event>& events,bool reuse=true){auto settings=model;settings.vertical.reuse_unchanged_prefix=reuse;n::NativeEstimatorPipeline pipeline(settings);std::vector<n::NativeEstimatorView> views;
            for(const auto& event:events){n::async::Input input;input.epoch=model.descriptor.source_epoch;input.kind=event.query?n::async::Kind::Tick:n::async::Kind::Evidence;
                if(!event.query)input.sample=f::measurement(scenario,event,model);
                auto out=pipeline.process(input,event.arrival,event.arrival);if(event.query)views.push_back(out);}
            return views;};
        const auto a=run(first),b=run(second),oracle=run(first,false);
        for(unsigned k=0;k<a.size();++k){const auto& x=a[k];const auto& y=b[k];++checks;
            if(!x.vertical.available||!y.vertical.available||!x.height.available||!y.height.available||x.flow.available!=y.flow.available||x.vertical.status!=y.vertical.status||x.height.earliest_us!=y.height.earliest_us||x.flow_sequence!=y.flow_sequence)throw std::runtime_error("arrival permutations changed output availability/status/identity");
            for(unsigned j=0;j<2;++j){++checks;if(std::abs(x.vertical.state[j].lower-y.vertical.state[j].lower)>1e-10||std::abs(x.vertical.state[j].upper-y.vertical.state[j].upper)>1e-10)throw std::runtime_error("arrival permutations changed vertical set");}
            for(unsigned j=0;j<2;++j){++checks;if(x.vertical.state[j].lower!=oracle[k].vertical.state[j].lower||x.vertical.state[j].upper!=oracle[k].vertical.state[j].upper)throw std::runtime_error("prefix reuse differs from full replay oracle");}
            if(x.flow.available)for(unsigned j=0;j<3;++j){++checks;if(std::abs(x.flow.enclosure[j].lower-y.flow.enclosure[j].lower)>1e-10||std::abs(x.flow.enclosure[j].upper-y.flow.enclosure[j].upper)>1e-10)throw std::runtime_error("arrival permutations changed flow set");}
            if(x.flow.available)for(unsigned j=0;j<3;++j){++checks;if(x.flow.enclosure[j].lower!=oracle[k].flow.enclosure[j].lower||x.flow.enclosure[j].upper!=oracle[k].flow.enclosure[j].upper)throw std::runtime_error("cached exposure differs from full replay oracle");}
        }
    }
    std::cout<<"native_arrivals checks="<<checks<<" opposite_arrival_jitter=true qualification_trials=0\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

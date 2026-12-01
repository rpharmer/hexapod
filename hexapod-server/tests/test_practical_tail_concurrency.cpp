#include "support/practical_tail_density.hpp"
#include <atomic>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace t=practical_local::tail;
int main(){try{
    t::AffineLaw law;law.count=15;
    for(size_t k=0;k<15;++k)law.columns[k][k%3]=1/std::sqrt(5.);
    const t::Density density(law);
    if(!density.valid()||density.storedComponents()!=32768)throw std::runtime_error("complete density unavailable");
    std::array<t::Vector,12> inputs{};std::array<double,12> reference{};
    for(size_t k=0;k<inputs.size();++k){inputs[k]={.1*double(k),-.07*double(k),.02};reference[k]=*density.logDensity(inputs[k]);}
    std::vector<double> calibration(100,100.);
    const t::CalibrationContext context{11,12,13,true};const auto region=t::calibrate(density,calibration,context);
    std::atomic<unsigned> checks{},failures{};
    std::array<std::thread,4> readers;
    for(auto& reader:readers)reader=std::thread([&]{
        for(unsigned repeat=0;repeat<3;++repeat)for(size_t k=0;k<inputs.size();++k){
            const auto score=density.logDensity(inputs[k]);const auto member=region.contains(density,inputs[k],context);
            if(!score||*score!=reference[k]||!member||!*member)++failures;
            ++checks;
        }
    });
    for(auto& reader:readers)reader.join();
    if(failures||checks!=144||region.control_authority||region.uncertainty_qualified)throw std::runtime_error("concurrent immutable density changed");
    std::cout<<"practical_tail_concurrency checks="<<checks<<" full_components=32768 readers=4 production_selected=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

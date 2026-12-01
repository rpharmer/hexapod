#pragma once
#include "observation/probabilistic_observer.hpp"
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

// TEST ONLY. Known synthetic errors layered onto actual acquired measurements;
// no truth/reference input, production noise injection or admission capability.
// This reproduces the three existing development noise FAMILIES, not the exact
// Python random stream or its frozen evidence. Every draw is keyed by acquisition
// identity so duplicates/order cannot redraw a sensor's error.
class NativeAcquisitionNoiseProbe final:public probabilistic_observer::IInputSource {
public:
    enum class Regime {Nominal, TwiceVarianceRange, PersistentShared, Combined};
    inline static constexpr std::array<double,9> persistent_sd{.001,.001,.001,.0005,.0005,.0005,.01,.01,.01};
    inline static constexpr std::array<double,9> shared{.0004,-.0003,.0002,.0002,-.0001,.00015,.003,-.002,.001};
    inline static constexpr std::array<double,9> independent{.0007,.0007,.0007,.0008,.0008,.0008,.01,.01,.01};
    NativeAcquisitionNoiseProbe(std::shared_ptr<probabilistic_observer::IInputSource> source,Regime regime,uint64_t seed)
        :source_(std::move(source)),regime_(regime),seed_(seed){
        if(!source_||!seed)throw std::invalid_argument("noise probe needs explicit source and seed");
    }
    std::optional<probabilistic_observer::Message> tryTake(uint64_t now)noexcept override{
        auto message=source_->tryTake(now);
        if(!message||message->type!=probabilistic_observer::Message::Type::Event)return message;
        return perturb(*message,regime_,seed_);
    }
    static probabilistic_observer::Message perturb(probabilistic_observer::Message message,Regime regime,uint64_t seed){
        namespace o=probabilistic_observer;
        if(message.type!=o::Message::Type::Event)return message;
        auto& e=message.event;const double scale=(regime==Regime::PersistentShared||regime==Regime::Combined)?1.7:1.;
        // Persistent nine-axis bias plus range bias, shared across the epoch.
        auto persistent=normals(seed,message.epoch,0,0);
        const auto white=normals(seed,message.epoch,uint64_t(e.kind)+1,e.sequence);
        if(e.kind==o::Kind::Imu){
            for(size_t i=0;i<9;++i)e.values[i]+=scale*persistent_sd[i]*persistent[i]+scale*shared[i]*white[0]+independent[i]*white[i+1];
        }else if(e.kind==o::Kind::Range)
            e.values[0]+=scale*.001*persistent[9]+.005*std::sqrt((regime==Regime::TwiceVarianceRange||regime==Regime::Combined)?2.:1.)*white[0];
        else if(e.kind==o::Kind::Flow){e.values[0]+=.000015*white[0];e.values[1]+=.000015*white[1];}
        return message;
    }
private:
    std::shared_ptr<probabilistic_observer::IInputSource> source_;const Regime regime_;const uint64_t seed_;
    static uint64_t mix(uint64_t x){x+=0x9e3779b97f4a7c15ULL;x=(x^(x>>30))*0xbf58476d1ce4e5b9ULL;
        x=(x^(x>>27))*0x94d049bb133111ebULL;return x^(x>>31);}
    static std::array<double,10> normals(uint64_t seed,uint64_t epoch,uint64_t kind,uint64_t sequence){
        std::mt19937_64 random(mix(mix(mix(seed)^epoch)^kind)^mix(sequence));
        const auto uniform=[&]{return (double(random()>>11)+.5)*0x1.0p-53;};
        std::array<double,10> out{};
        for(size_t i=0;i<10;i+=2){const double radius=std::sqrt(-2*std::log(uniform())),angle=2*std::acos(-1.)*uniform();
            out[i]=radius*std::cos(angle);out[i+1]=radius*std::sin(angle);}
        return out;
    }
};

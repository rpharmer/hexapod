#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_acceleration_support.hpp"
#include <iostream>
namespace n=practical_native;namespace e=n::experimental;
namespace {
unsigned checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&x.upper>=value;}
struct Fixture {
    n::NativeEstimatorModel model=native_qualification::candidate(false,true);
    n::NativeHistory<32> history{model.descriptor,n::HistoryAdmission::IdentityOnly};
    Fixture(){model.temporal.force_rate_mps3=3;model.inertial.angular_acceleration_bound_radps2=0;model.inertial.imu_origin_body={};
        for(uint64_t seq=1;seq<=2;++seq)for(size_t role=1;role<=2;++role){n::HistorySample p;auto& t=p.timing;
            t.clock_domain=model.descriptor.clock_domain;t.stream=model.descriptor.streams[role];t.sequence=seq;
            t.earliest_end_us=1010000+(seq-1)*10000-500;t.latest_end_us=t.earliest_end_us+500;
            t.role=role==1?hexapod_bridge::timing::Role::ImuRaw:hexapod_bridge::timing::Role::ImuQuaternion;
            t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            if(role==1){p.values[0]=double(seq-1)*.03;p.values[2]=9.80665;}else p.values[0]=1;
            check(history.insert(p,model.descriptor.source_epoch,1022000)==n::HistoryError::None,"fixture history admission");}
    }
    e::AccelerationSupportSpan span(uint64_t start=1014000,uint64_t end=1016000)const{return e::buildAccelerationSupport(model.descriptor,history,1022000,start,end,model.temporal,model.geometry,model.inertial);}
    e::AccelerationIntersection merge(const e::AccelerationSupportSpan& p,uint64_t now=1022000)const{return e::intersectAccelerationSupport(model.descriptor,p,
        model.inertial.evidence.artifact_sha256,model.temporal.evidence.artifact_sha256,model.geometry,now,false);}
};
void wholeSpan(){const Fixture f;const auto p=f.span();const auto result=f.merge(p);
    check(p.available&&p.count==4&&result.available,"multi-support span unavailable");
    for(unsigned k=0;k<=1000;++k){const double t=.014+.002*k/1000;
        check(contains(result.bounds[0],3*(t-.01))&&contains(result.bounds[1],0)&&contains(result.bounds[2],0),"known acceleration escaped whole-span intersection");}
    for(size_t k=0;k<p.count;++k)for(size_t axis=0;axis<3;++axis){const auto x=p.premises[k].acceleration_local_mps2[axis];
        check(result.bounds[axis].lower>=x.lower&&result.bounds[axis].upper<=x.upper,"multi-support result is not subset of every premise");}
    check(result.bounds[0].upper-result.bounds[0].lower<p.premises[0].acceleration_local_mps2[0].upper-p.premises[0].acceleration_local_mps2[0].lower-.005,"second raw support failed to constrain span");
    check(p.premises[0].evidence[0].earliest_end_us==1019500||p.premises[0].evidence[0].earliest_end_us==1009500,"source acquisition retimed to span");
    check(!p.control_authority&&!p.native_qualified&&!p.uncertainty_qualified,"multi-support factory granted authority");
}
void invalid(){const Fixture f;for(unsigned variant=0;variant<13;++variant){auto p=f.span();
        if(variant==0)p.count=0;
        if(variant==1)p.count=5;
        if(variant==2)p.available=false;
        if(variant==3)p.error=n::PhysicalError::InvalidInput;
        if(variant==4)p.premises[3].epoch++;
        if(variant==5)p.premises[3].temporal_sha256[0]^=1;
        if(variant==6)p.premises[3].evidence[0].clock_domain[0]^=1;
        if(variant==7)p.premises[3].earliest_us++;
        if(variant==8)p.premises[3].evaluated_us=1022001;
        if(variant==9)p.premises[3].acceleration_local_mps2[0]={NAN,NAN};
        if(variant==10)p.premises[3].acceleration_local_mps2[0]={100,101};
        if(variant==11)p.premises[3]=p.premises[0];
        if(variant==12)p.premises[3].available=false;
        check(!f.merge(p).available,"invalid/stale/conflicting extra premise accepted");}
    check(!f.merge(f.span(),1080001).available,"support age renewed by derived span");
}
void consumption(){const Fixture f;std::vector<e::AccelerationSupportSpan> support;
    for(uint64_t t=1000000;t<1022000;t+=1000)support.push_back(f.span(t,t+1000));
    e::ExposureMean identity;identity.available=true;identity.epoch=f.model.descriptor.source_epoch;
    identity.geometry_sha256=f.model.geometry.evidence.artifact_sha256;identity.temporal_sha256=f.model.temporal.evidence.artifact_sha256;
    auto& stamp=identity.flow;stamp.clock_domain=f.model.descriptor.clock_domain;stamp.stream=f.model.descriptor.streams[3];stamp.sequence=1;
    stamp.earliest_end_us=stamp.latest_end_us=1020000;stamp.integration_us=20000;stamp.role=hexapod_bridge::timing::Role::Flow;
    stamp.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
    e::DeclaredFlowGeometrySpan g;g.start_us=1000000;g.end_us=1020000;g.geometry_sha256=identity.geometry_sha256;g.temporal_sha256=identity.temporal_sha256;
    g.matrix_rad_per_m={n::NativeEnclosure{5,5},n::NativeEnclosure{},n::NativeEnclosure{},n::NativeEnclosure{-5,-5}};
    const std::array<n::NativeEnclosure,2> angle{n::NativeEnclosure{.010005,.010005},n::NativeEnclosure{}};
    auto out=e::solveWithAccelerationSupport(f.model.descriptor,identity,f.model.inertial.evidence.artifact_sha256,f.model.geometry,angle,std::array{g},support,1022000,false,true);
    check(out.available&&contains(out.local_velocity_mps[0],.100216)&&contains(out.local_velocity_mps[1],0),"complete multi-support solve lost independent polynomial truth");
    support[5].premises[3].inertial_sha256[0]^=1;
    out=e::solveWithAccelerationSupport(f.model.descriptor,identity,f.model.inertial.evidence.artifact_sha256,f.model.geometry,angle,std::array{g},support,1022000,false,true);
    check(!out.available,"solver consumed primary but ignored corrupt additional witness");
}
}
int main(){try{wholeSpan();invalid();consumption();std::cout<<"native_acceleration_support checks="<<checks<<" qualification_admitted=false hardware_io=false\n";return 0;}
catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

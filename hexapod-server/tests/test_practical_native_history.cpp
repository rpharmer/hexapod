#include "support/native_history_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace n=practical_native;namespace t=hexapod_bridge::timing;using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
void identity(){const auto d=descriptor();const auto b=bounds(d);n::NativeHistory<> h(d);
    check(h.query(1000000,b).error==n::HistoryError::MissingFlow,"empty history published evidence");
    h.insert(sample(3),d.source_epoch,1000000);
    check(h.query(1000000,b).error==n::HistoryError::MissingSupport,"flow supplied missing supports");
    for(size_t r=0;r<3;++r)check(h.insert(sample(r),d.source_epoch,1000000)==n::HistoryError::None,"support insert failed");
    auto out=h.query(1000000,b);check(out.available,"valid bounded native history unavailable");
    check(out.intervals.exposure_earliest_start_us==968000&&out.intervals.exposure_latest_end_us==990000,"history narrowed exposure");
    check(!out.control_authority&&!out.native_qualified&&!out.uncertainty_qualified,"history granted authority");
    check(h.insert(sample(3),d.source_epoch,1010000)==n::HistoryError::None,"identical duplicate failed");
    check(h.statistics().duplicates==1&&h.statistics().inserted==4,"duplicate became new evidence");
    check(!h.query(1020000,b).available,"oldest flow start was freshened by duplicate arrival");
    auto changed=sample(3);changed.values[1]=.001;
    check(h.insert(changed,d.source_epoch,1010000)==n::HistoryError::ConflictingIdentity,"conflicting flow identity not fenced");
    check(!h.query(1010000,b).available,"conflicting identity left a usable cached value");
}
void faults(){const auto d=descriptor();const auto b=bounds(d);
    for(size_t kind=0;kind<10;++kind){n::NativeHistory<> h(d);auto s=sample(0);uint64_t epoch=d.source_epoch,received=1000000;
        if(kind==0)s.timing.clock_domain[0]=9;
        if(kind==1)s.timing.stream[0]=9;
        if(kind==2)++epoch;
        if(kind==3)s.timing.basis=t::Basis::SyntheticExact;
        if(kind==4){s.timing.basis=t::Basis::HostChunkReceipt;s.timing.earliest_end_us=s.timing.latest_end_us;}
        if(kind==5)s.values[0]=std::numeric_limits<double>::quiet_NaN();
        if(kind==6)s.values[1]=2;
        if(kind==7)received=980000;
        if(kind==8)s.timing.role=t::Role::VerticalPrior;
        if(kind==9)s.quality=1;
        check(h.insert(s,epoch,received)!=n::HistoryError::None,"invalid source/sample accepted");
        check(!h.query(1000000,b).available&&h.statistics().faults==1,"fault did not fence history");
    }
    auto missing=d;missing.evidence[size_t(n::Premise::AcquisitionTiming)].state=n::State::Unknown;
    n::NativeHistory<> unconfigured(missing);check(unconfigured.insert(sample(0),d.source_epoch,1000000)==n::HistoryError::NotConfigured,"unknown model admitted");
    n::NativeHistory<> reversed(d);reversed.insert(sample(0),d.source_epoch,1000000);
    check(reversed.insert(sample(1),d.source_epoch,999999)==n::HistoryError::ClockReversed,"receipt clock reversal accepted");
    n::NativeHistory<> conflict(d);conflict.insert(sample(0,2,990000),d.source_epoch,1000000);
    check(conflict.insert(sample(0,1,995000),d.source_epoch,1000000)==n::HistoryError::SequenceTimeConflict,"inverted sample-time bounds accepted");
    n::NativeHistory<> fault(d);for(size_t r=0;r<4;++r)fault.insert(sample(r),d.source_epoch,1000000);
    check(fault.query(1000000,b).available,"pre-fault query failed");fault.sourceFault();
    check(!fault.query(1000000,b).available&&fault.terminal()==n::HistoryError::SourceFault,"source fault resurrected old evidence");
}
void permutations(){const auto d=descriptor();const auto b=bounds(d);std::vector<n::HistorySample> samples;
    n::NativeHistory<> nested(d);auto wide=sample(0,1),narrow=sample(0,2);
    wide.timing.earliest_end_us=970000;wide.timing.latest_end_us=995000;
    narrow.timing.earliest_end_us=980000;narrow.timing.latest_end_us=990000;
    check(nested.insert(wide,d.source_epoch,1000000)==n::HistoryError::None&&nested.insert(narrow,d.source_epoch,1000000)==n::HistoryError::None,
        "nested time bounds were mistaken for an impossible sample order");
    n::NativeHistory<> nonlocal(d);auto first=sample(0,1),middle=sample(0,2),last=sample(0,3);
    first.timing.earliest_end_us=980000;first.timing.latest_end_us=995000;
    middle.timing.earliest_end_us=970000;middle.timing.latest_end_us=990000;
    last.timing.earliest_end_us=965000;last.timing.latest_end_us=975000;
    nonlocal.insert(first,d.source_epoch,1000000);nonlocal.insert(middle,d.source_epoch,1000000);
    check(nonlocal.insert(last,d.source_epoch,1000000)==n::HistoryError::SequenceTimeConflict,"nonlocal time-order contradiction missed");
    for(size_t r=0;r<4;++r)for(uint64_t k=1;k<=4;++k)samples.push_back(sample(r,k,960000+k*7000));
    std::mt19937 rng(0x713a);std::array<t::Evidence,4> reference{};
    for(size_t run=0;run<300;++run){std::shuffle(samples.begin(),samples.end(),rng);n::NativeHistory<8> h(d);
        for(const auto& s:samples)check(h.insert(s,d.source_epoch,1000000)==n::HistoryError::None,"out-of-order support rejected");
        const auto out=h.query(1000000,b);check(out.available,"permuted history unavailable");
        if(!run)reference=out.intervals.original_timing;
        for(size_t r=0;r<4;++r)check(n::sameTiming(reference[r],out.intervals.original_timing[r]),"selection depended on arrival order");
        // No total chronology is invented from overlapping bounded timestamps.
        check(out.intervals.original_timing[1].earliest_end_us<out.intervals.original_timing[1].latest_end_us,"uncertain stamp collapsed");
    }
}
void retention(){const auto d=descriptor();const auto b=bounds(d);n::NativeHistory<2> h(d);
    for(size_t r=0;r<4;++r)for(auto k:{uint64_t(1),uint64_t(3),uint64_t(4)})
        check(h.insert(sample(r,k,960000+k*7000),d.source_epoch,1000000)==n::HistoryError::None,"bounded insertion failed");
    check(h.statistics().evictions==4,"retention evictions hidden");
    check(h.query(1000000,b,1).error==n::HistoryError::Evicted,"evicted flow silently replaced by latest");
    check(h.insert(sample(0,2,974000),d.source_epoch,1000000)==n::HistoryError::Evicted,"late unretainable input accepted");
    check(h.query(1000000,b).available,"bounded retention unnecessarily broke valid latest view");
    check(h.statistics().discarded_old==1,"late retention discard not reported");
    n::NativeHistory<> gap(d);gap.insert(sample(0,1),d.source_epoch,1000000);gap.insert(sample(0,3),d.source_epoch,1000000);
    check(gap.statistics().retained_sequence_gaps[0]==1,"latest-cache sequence gap hidden");
    gap.insert(sample(0,2),d.source_epoch,1000000);check(gap.statistics().retained_sequence_gaps[0]==0,"late hole fill not reflected");
    n::NativeHistory<> huge(d);huge.insert(sample(0,1),d.source_epoch,1000000);huge.insert(sample(0,UINT64_MAX),d.source_epoch,1000000);
    check(huge.statistics().retained_sequence_gaps[0]==UINT64_MAX-2,"large sequence gap overflow");
    std::vector<n::HistorySample> samples;for(size_t r=0;r<4;++r)for(uint64_t seq=1;seq<=8;++seq)samples.push_back(sample(r,seq,960000+seq*3000));
    std::mt19937 rng(0x1a52);std::array<t::Evidence,4> reference{};
    for(size_t run=0;run<100;++run){std::shuffle(samples.begin(),samples.end(),rng);n::NativeHistory<2> permuted(d);
        for(const auto& s:samples){const auto error=permuted.insert(s,d.source_epoch,1000000);
            check(error==n::HistoryError::None||error==n::HistoryError::Evicted,"retention-order insertion faulted");}
        const auto value=permuted.query(1000000,b);check(value.available,"retention-order query failed");
        if(!run)reference=value.intervals.original_timing;
        for(size_t r=0;r<4;++r)check(n::sameTiming(reference[r],value.intervals.original_timing[r]),"retained-set selection depended on arrival order");}
}
}
int main(){try{identity();faults();permutations();retention();std::cout<<"native_history checks="<<checks<<" acquisition_intervals_preserved=true control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

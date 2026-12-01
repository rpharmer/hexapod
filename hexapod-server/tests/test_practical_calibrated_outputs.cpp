#include "support/practical_calibrated_outputs.hpp"
#include <iostream>
#include <stdexcept>

namespace t=practical_local::tail;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
}
int main(){try{
    t::AffineLaw law;law.count=3;for(size_t k=0;k<3;++k)law.columns[k][k]=1;
    const t::Density shape(law);const t::CalibrationContext context{101,102,103,true};
    const t::Matrix c{{{.0001,.00002,-.00001},{.00002,.0004,.0001},{-.00001,.0001,.0009}}};
    const t::Vector error{.005,.01,-.02};const auto score=t::outputScores(shape,error,c,context);
    check(bool(score),"valid output scores rejected");
    check(std::abs(score->values[0]-.5)<1e-12,"height score wrong");
    const double det=c[1][1]*c[2][2]-c[1][2]*c[1][2];
    const double planar=std::sqrt((c[2][2]*error[1]*error[1]-2*c[1][2]*error[1]*error[2]+c[1][1]*error[2]*error[2])/det);
    check(std::abs(score->values[1]-planar)<1e-12,"height-conditioned score substituted for planar marginal");
    std::vector<t::OutputScores> samples(2048,*score);
    for(size_t k=0;k<samples.size();++k)samples[k].values={double(k),double(k)*2,double(k)*3-10};
    const auto region=t::OutputRegions::fit(shape,samples,context);
    check(region.available()&&region.rank()==1947&&region.samples()==2048,"bounded finite-sample rank wrong");
    check(region.thresholds()==std::array<double,3>{1946,3892,5828},"output quantiles changed");
    check(!region.control_authority&&!region.uncertainty_qualified,"uncalibrated candidate granted authority");
    check(bool(region.contains(shape,error,c,context)),"valid region unavailable");
    auto other=context;other.source_epoch=104;check(!region.contains(shape,error,c,other),"calibration transferred to another epoch");
    other=context;other.geometry=104;check(!region.contains(shape,error,c,other),"calibration transferred to another geometry/profile");
    other=context;other.noise_law=104;check(!region.contains(shape,error,c,other),"calibration transferred to another noise law");
    other=context;other.synthetic_exchangeable=false;check(!region.contains(shape,error,c,other),"native qualification invented");
    auto changed=law;changed.large_variance=16;const t::Density different(changed);
    check(!region.contains(different,error,c,context),"new density borrowed old calibration");
    auto bad=c;bad[0][0]=.00040001;check(!t::outputScores(shape,error,bad,context),"height std limit relaxed");
    bad=c;bad[1][1]=.00360001;check(!t::outputScores(shape,error,bad,context),"velocity std limit relaxed");
    bad=c;bad[2][2]=0;check(!t::outputScores(shape,error,bad,context),"singular covariance repaired");
    samples[0].context=other;check(!t::OutputRegions::fit(shape,samples,context).available(),"mixed calibration provenance accepted");
    samples[0]=*score;samples[0].values[1]=-1;check(!t::OutputRegions::fit(shape,samples,context).available(),"invalid planar calibration score accepted");
    samples[0]=*score;samples[0].values[2]=std::numeric_limits<double>::infinity();check(!t::OutputRegions::fit(shape,samples,context).available(),"nonfinite joint calibration accepted");
    samples.resize(18);check(!t::OutputRegions::fit(shape,samples,context).available(),"insufficient finite calibration accepted");
    samples.assign(2049,*score);check(!t::OutputRegions::fit(shape,samples,context).available(),"calibration budget unbounded");
    std::cout<<"practical_calibrated_outputs checks="<<checks<<" development_scored=false runtime_selected=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

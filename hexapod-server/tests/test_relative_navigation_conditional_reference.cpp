#include "support/relative_navigation_conditional_reference.hpp"
#include <iostream>
#include <stdexcept>
namespace rn=test_local::relative_navigation;
namespace {
size_t checks{};
void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
const std::array<double,6> prior{.05,.1,.15,.2,.25,.25};
std::vector<rn::ConditionalReferenceChain> chains(){std::vector<rn::ConditionalReferenceChain> c;
    for(size_t n=0;n<6;++n)for(size_t k=0;k<4;++k)c.push_back({n,100+n*4+k,831+n*4+k});
    return c;}
struct Fixture {std::vector<rn::ConditionalReferenceRow> rows;std::array<std::array<double,3>,6> q{};std::array<double,6> z{};};
Fixture finite(){Fixture f;
    // Every target sums to 8, but has a different original kernel scale.
    for(size_t n=0;n<6;++n){f.q[n]={double(1+n%3),double(2+n%2),0};f.q[n][2]=8-f.q[n][0]-f.q[n][1];
        const double scale=double(n+1);for(double& x:f.q[n]){x*=scale;f.z[n]+=x;}}
    for(size_t c=0;c<24;++c){const size_t n=c/4;size_t sequence=0;
        for(size_t repeat=0;repeat<32;++repeat)for(size_t x=0;x<3;++x)for(size_t k=0;k<size_t(f.q[n][x]/double(n+1));++k){
            rn::ConditionalReferenceRow row;row.chain=c;row.sequence=sequence++;row.density.origin=n;
            for(size_t m=0;m<6;++m){row.density.log_kernel[m]=std::log(f.q[m][x]);const double v=double(x)+.25*double(m);
                row.value[m]={v,double(v<1.5),double(v<=1.5)};}f.rows.push_back(std::move(row));}}
    return f;
}
void algebra(){auto f=finite();rn::ConditionalReferenceResult fit;
    require(rn::estimateConditionalReference(f.rows,chains(),prior,{},fit)==rn::ConditionalNormalizerStatus::Valid,"finite conditional reference failed");
    double z=0;for(size_t n=0;n<6;++n)z+=prior[n]*f.z[n];std::vector<double> exact(3);
    for(size_t n=0;n<6;++n)for(size_t x=0;x<3;++x){const double w=prior[n]*f.q[n][x]/z,v=double(x)+.25*double(n);
        exact[0]+=w*v;exact[1]+=w*double(v<1.5);exact[2]+=w*double(v<=1.5);}
    for(size_t k=0;k<3;++k)require(std::abs(fit.estimate[k]-exact[k])<1e-9,"normalizer/functional composition differs from direct original mixture");
    require(fit.estimate[2]>fit.estimate[1],"CDF atom erased");
    for(size_t n=0;n<6;++n)require(std::abs(fit.model_mass[n]-prior[n]*f.z[n]/z)<1e-9,"prior double counted");
    // Numerical derivative at fixed rows: retain both the r-weight derivative
    // and normalizer score effect; no independently estimated error bars.
    for(size_t j=1;j<6;++j){auto plus=fit.normalizer.log_ratios,minus=plus;plus[j]+=1e-4;minus[j]-=1e-4;
        std::vector<double> a(3),b(3);double za=0,zb=0;
        for(const auto& row:f.rows){rn::conditional_reference_detail::Point pa,pb;
            require(rn::conditional_reference_detail::point(row,fit.normalizer.counts,plus,prior,pa)&&rn::conditional_reference_detail::point(row,fit.normalizer.counts,minus,prior,pb),"derivative point invalid");
            const double wa=std::exp(pa.weight),wb=std::exp(pb.weight);za+=wa;zb+=wb;
            for(size_t k=0;k<3;++k){a[k]+=wa*pa.value[k];b[k]+=wb*pb.value[k];}}
        for(size_t k=0;k<3;++k){const double numeric=(a[k]/za-b[k]/zb)/2e-4;
            if(std::abs(numeric-fit.functional_eta_derivative[k][j-1])>=1e-8)std::cerr<<"derivative "<<j<<' '<<k<<": "<<numeric<<" vs "<<fit.functional_eta_derivative[k][j-1]<<'\n';
            require(std::abs(numeric-fit.functional_eta_derivative[k][j-1])<1e-8,"functional eta derivative wrong");}}
    // Replace one row by a different atom, respecting its fixed origin. The
    // full re-fit must agree with the joint influence prediction to O(N^-2).
    auto changed=f.rows;const size_t index=0;auto replacement=changed[3];replacement.chain=changed[index].chain;replacement.sequence=changed[index].sequence;
    changed[index]=replacement;rn::ConditionalReferenceResult other;
    require(rn::estimateConditionalReference(changed,chains(),prior,{},other)==rn::ConditionalNormalizerStatus::Valid,"perturbed refit failed");
    // Evaluate the new point's influence at the ORIGINAL estimated law.
    rn::conditional_reference_detail::Point p;require(rn::conditional_reference_detail::point(replacement,fit.normalizer.counts,fit.normalizer.log_ratios,prior,p),"new point invalid");
    rn::conditional_normalizer_detail::Evaluation h;double sum=0;std::vector<rn::conditional_reference_detail::Point> points(f.rows.size());
    for(size_t s=0;s<f.rows.size();++s){require(rn::conditional_reference_detail::point(f.rows[s],fit.normalizer.counts,fit.normalizer.log_ratios,prior,points[s]),"old point invalid");sum+=std::exp(points[s].weight);
        for(size_t i=1;i<6;++i)for(size_t j=1;j<6;++j)h.hessian[i][j]+=(i==j?points[s].probability[i]*(1-points[s].probability[i]):-points[s].probability[i]*points[s].probability[j])/double(f.rows.size());}
    for(size_t j=1;j<6;++j)h.gradient[j]=double(replacement.density.origin==j)-p.probability[j];
    rn::conditional_normalizer_detail::Vector ei;double ratio=0;require(rn::conditional_normalizer_detail::direction(h,1e-14,1e-12,ei,ratio),"new influence solve invalid");
    for(size_t k=0;k<3;++k){double hi=double(f.rows.size())*std::exp(p.weight)*(p.value[k]-fit.estimate[k])/sum;
        for(size_t j=1;j<6;++j)hi+=fit.functional_eta_derivative[k][j-1]*ei[j];
        const double prediction=(hi-fit.influence[index][k+5])/double(f.rows.size());
        require(std::abs((other.estimate[k]-fit.estimate[k])-prediction)<2e-7,"joint score/function influence misses refit (cross-term/sign error)");}
    // Reordering complete chain blocks preserves chronology and covariance.
    auto reversed=f.rows;std::stable_sort(reversed.begin(),reversed.end(),[](const auto& a,const auto& b){return a.chain>b.chain;});
    require(rn::estimateConditionalReference(reversed,chains(),prior,{},other)==rn::ConditionalNormalizerStatus::Valid,"chain block order invalid");
    for(size_t k=0;k<3;++k)require(std::abs(other.estimate[k]-fit.estimate[k])<1e-10,"block order changed functional");
    for(size_t i=0;i<8;++i)for(size_t j=0;j<8;++j)require(std::abs(other.covariance[i][j]-fit.covariance[i][j])<1e-12,"block order changed variance");
}
struct Random {uint64_t state;double uniform(){state^=state<<13;state^=state>>7;state^=state<<17;return (double(state>>11)+.5)/9007199254740992.;}
    double normal(){return std::sqrt(-2*std::log(uniform()))*std::cos(6.2831853071795864769*uniform());}};
void correlated(){const double rho=.85;const size_t length=512,repeats=32;double batch=0,iid=0,squared_error=0;
    for(size_t r=0;r<repeats;++r){std::vector<rn::ConditionalReferenceRow> rows;Random rng{921773+r*7177};
        for(size_t c=0;c<24;++c){double x=rng.normal();for(size_t s=0;s<length;++s){x=rho*x+std::sqrt(1-rho*rho)*rng.normal();rn::ConditionalReferenceRow row;
            row.chain=c;row.sequence=s;row.density.origin=c/4;row.density.log_kernel.fill(0);for(auto& v:row.value)v={x};rows.push_back(std::move(row));}}
        rn::ConditionalReferenceSettings settings;settings.batch_length=32;rn::ConditionalReferenceResult fit;
        require(rn::estimateConditionalReference(rows,chains(),prior,settings,fit)==rn::ConditionalNormalizerStatus::Valid,"stationary AR control failed");
        batch+=fit.covariance[5][5];squared_error+=fit.estimate[0]*fit.estimate[0];
        // Deliberately wrong IID uncertainty, a negative control only.
        for(size_t c=0;c<24;++c){double mean=0,var=0;for(size_t s=0;s<length;++s)mean+=fit.influence[c*length+s][5]/double(length);
            for(size_t s=0;s<length;++s){const double d=fit.influence[c*length+s][5]-mean;var+=d*d;}
            iid+=double(length)*var/double(length-1)/double(rows.size()*rows.size());}
    }
    batch/=double(repeats);iid/=double(repeats);squared_error/=double(repeats);
    double factor=1;for(size_t lag=1;lag<length;++lag)factor+=2*(1-double(lag)/double(length))*std::pow(rho,double(lag));
    const double exact=factor/double(24*length);
    require(batch/exact>.6&&batch/exact<1.4,"batch variance scaling disagrees with analytic stationary AR mean variance");
    require(batch/iid>5&&squared_error/iid>4,"IID false-precision negative control not exposed");
    require(squared_error/exact>.45&&squared_error/exact<1.8,"fixed AR control stream inconsistent with analytic reference");
    std::cout<<"{\"correlated_toy_replicates\":"<<repeats<<",\"batch_variance_over_exact\":"<<batch/exact<<",\"wrong_iid_variance_over_exact\":"<<iid/exact<<"}\n";
}
void failures(){const auto f=finite();rn::ConditionalReferenceResult sentinel;sentinel.estimate={771};
    const auto fail=[&](const auto& rows,const auto& cs,const auto& p,const auto& settings,rn::ConditionalNormalizerStatus status){auto out=sentinel;
        require(rn::estimateConditionalReference(rows,cs,p,settings,out)==status,"wrong conditional reference rejection");require(out.estimate==sentinel.estimate,"failure published partial reference");};
    auto cs=chains();cs[1].seed=cs[0].seed;fail(f.rows,cs,prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    cs=chains();cs[1].role=cs[0].role;fail(f.rows,cs,prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    cs=chains();cs.pop_back();fail(f.rows,cs,prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    auto rows=f.rows;rows[1].sequence=0;fail(rows,chains(),prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    rows=f.rows;rows[0].value[1][0]=NAN;fail(rows,chains(),prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    rows=f.rows;rows[0].value[1].clear();fail(rows,chains(),prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    rows=f.rows;rows[0].density.log_kernel[1]=-INFINITY;fail(rows,chains(),prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
    rows=f.rows;rows.pop_back();fail(rows,chains(),prior,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Unresolved);
    auto settings=rn::ConditionalReferenceSettings{};settings.batch_length=64;fail(f.rows,chains(),prior,settings,rn::ConditionalNormalizerStatus::Unresolved);
    settings={};settings.minimum_batches=1;fail(f.rows,chains(),prior,settings,rn::ConditionalNormalizerStatus::Invalid);
    auto p=prior;p[0]+=.01;fail(f.rows,chains(),p,rn::ConditionalReferenceSettings{},rn::ConditionalNormalizerStatus::Invalid);
}
}
int main(){try{algebra();correlated();failures();std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"joint_normalizer_functional_uncertainty\":true,\"reference_qualified\":false,\"production_connected\":false}\n";return 0;}
catch(const std::exception& e){std::cerr<<"conditional reference: "<<e.what()<<'\n';return 1;}}

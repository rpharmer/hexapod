#include "support/relative_navigation_conditional_normalizer.hpp"
#include <iostream>
#include <stdexcept>
namespace rn=test_local::relative_navigation;
namespace {
size_t checks{};
void require(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
using Row=rn::ConditionalNormalizerRow;
struct Fixture {std::vector<Row> rows;std::vector<size_t> atom;std::array<std::array<double,7>,6> q{};std::array<double,6> z{};};
Fixture finite(unsigned kind,bool unequal){
    Fixture f;
    for(size_t i=0;i<6;++i)for(size_t x=0;x<7;++x){
        f.q[i][x]=kind==0?1+((i+1)*(x+2)+x*x)%11:kind==1?(x==i||x==i+1?1+(i+x)%5:0):kind==2?double(i+1):
            double(1+((i+3)*(x+kind+1)+(i*kind+7)*(x*x+1)+kind*kind)%17);
        f.z[i]+=f.q[i][x];
    }
    for(size_t i=0;i<6;++i)for(size_t x=0;x<7;++x)for(size_t k=0;k<size_t(f.q[i][x])*(unequal?1+2*i:1);++k){
        Row row;row.origin=i;
        for(size_t j=0;j<6;++j)row.log_kernel[j]=f.q[j][x]>0?std::log(f.q[j][x]):-INFINITY;
        f.rows.push_back(row);f.atom.push_back(x);
    }
    return f;
}
double logAdd(double a,double b){if(a==-INFINITY)return b;if(b==-INFINITY)return a;const double m=std::max(a,b);return m+std::log(std::exp(a-m)+std::exp(b-m));}
void moments(const Fixture& f,const rn::ConditionalNormalizerResult& fit){
    const std::array<double,6> prior{.05,.1,.15,.2,.25,.25};std::array<double,6> mass{};
    require(rn::conditionalNormalizerModelMass(fit,prior,mass),"prior mass assembly failed");
    double normalizer=0;for(size_t i=0;i<6;++i)normalizer+=prior[i]*f.z[i];
    for(size_t i=0;i<6;++i)require(std::abs(mass[i]-prior[i]*f.z[i]/normalizer)<1e-9,"original prior not applied exactly once");
    double expected_mean=0,expected_left=0,expected_right=0;
    for(size_t i=0;i<6;++i)for(size_t x=0;x<7;++x){const double value=.25*double(i)+.5*double(x),p=prior[i]*f.q[i][x]/normalizer;
        expected_mean+=p*value;expected_left+=p*double(value<1.5);expected_right+=p*double(value<=1.5);}
    double log_z=-INFINITY;for(size_t i=0;i<6;++i)log_z=logAdd(log_z,std::log(prior[i])+fit.log_ratios[i]);
    double sum=0,mean=0,left=0,right=0;
    for(size_t n=0;n<f.rows.size();++n){const auto& row=f.rows[n];double den=-INFINITY;
        for(size_t i=0;i<6;++i)den=logAdd(den,std::log(double(fit.counts[i]))+row.log_kernel[i]-fit.log_ratios[i]);
        for(size_t i=0;i<6;++i){const double w=std::exp(std::log(prior[i])+row.log_kernel[i]-den-log_z),value=.25*double(i)+.5*double(f.atom[n]);
            sum+=w;mean+=w*value;left+=w*double(value<1.5);right+=w*double(value<=1.5);}
    }
    require(std::abs(sum-1)<1e-9&&std::abs(mean-expected_mean)<1e-9&&std::abs(left-expected_left)<1e-9&&std::abs(right-expected_right)<1e-9,"finite mixture mean/both CDF limits disagree with direct enumeration");
    require(right>left,"CDF atom lost inclusive/left distinction");
    double wrong=0;for(size_t i=0;i<6;++i)wrong+=prior[i]*prior[i]*f.z[i];double error=0;
    for(size_t i=0;i<6;++i)error=std::max(error,std::abs(mass[i]-prior[i]*prior[i]*f.z[i]/wrong));
    require(error>.01,"doubled prior negative control did not distinguish wrong target");
}
void exactFinite(){
    for(unsigned kind=0;kind<3;++kind)for(bool unequal:{false,true}){
        auto f=finite(kind,unequal);rn::ConditionalNormalizerResult fit;rn::ConditionalNormalizerSettings settings;
        require(rn::solveConditionalNormalizers(f.rows,settings,fit)==rn::ConditionalNormalizerStatus::Valid,"finite normalizer failed");
        for(size_t i=0;i<6;++i)require(std::abs(fit.log_ratios[i]-std::log(f.z[i]/f.z[0]))<1e-8,"finite normalizer ratio is wrong");
        require(fit.score_residual<=settings.score_tolerance&&fit.newton_step_residual<=settings.log_ratio_step_tolerance&&fit.iterations<settings.maximum_iterations&&std::isfinite(fit.cholesky_pivot_ratio),"invalid numerical convergence report");
        moments(f,fit);
        auto reversed=f.rows;std::reverse(reversed.begin(),reversed.end());rn::ConditionalNormalizerResult other;
        require(rn::solveConditionalNormalizers(reversed,settings,other)==rn::ConditionalNormalizerStatus::Valid,"row permutation failed");
        for(size_t i=0;i<6;++i)require(std::abs(other.log_ratios[i]-fit.log_ratios[i])<1e-8,"row order changed normalization");
        const std::array<size_t,6> order{4,1,5,0,3,2};auto permuted=f.rows;
        for(auto& row:permuted){const auto old=row.log_kernel;for(size_t i=0;i<6;++i){row.log_kernel[i]=old[order[i]];if(order[i]==row.origin)row.origin=6+i;}
            row.origin-=6;}
        require(rn::solveConditionalNormalizers(permuted,settings,other)==rn::ConditionalNormalizerStatus::Valid,"node permutation failed");
        for(size_t i=0;i<6;++i)require(std::abs(other.log_ratios[i]-(fit.log_ratios[order[i]]-fit.log_ratios[order[0]]))<1e-8,"node/gauge permutation changed ratios");
        auto shifted=f.rows;const std::array<double,6> columns{-700,700,-300,100,0,-500};
        for(size_t n=0;n<shifted.size();++n)for(size_t i=0;i<6;++i)shifted[n].log_kernel[i]+=10000.+3.*double(f.atom[n])+columns[i];
        require(rn::solveConditionalNormalizers(shifted,settings,other)==rn::ConditionalNormalizerStatus::Valid,"log-scale conditioning failed");
        for(size_t i=0;i<6;++i)require(std::abs(other.log_ratios[i]-(fit.log_ratios[i]+columns[i]-columns[0]))<1e-8,"column scale was not restored");
        auto duplicated=f.rows;duplicated.insert(duplicated.end(),f.rows.begin(),f.rows.end());
        require(rn::solveConditionalNormalizers(duplicated,settings,other)==rn::ConditionalNormalizerStatus::Valid,"whole-data repeat failed");
        for(size_t i=0;i<6;++i)require(std::abs(other.log_ratios[i]-fit.log_ratios[i])<1e-8,"whole-data repeat changed ratios");
        // Repeating data is NOT additional independent precision evidence.
        if(unequal&&kind==0){rn::conditional_normalizer_detail::Vector logs{},eta{};
            for(size_t i=0;i<6;++i)eta[i]=std::log(f.z[i]/f.z[0]);
            rn::conditional_normalizer_detail::Evaluation wrong;
            require(rn::conditional_normalizer_detail::evaluate(f.rows,logs,eta,wrong),"wrong-count control invalid");
            double residual=0;for(double x:wrong.gradient)residual=std::max(residual,std::abs(x));
            require(residual>.01,"equal-count/ESS-pseudocount negative control not detected");
        }
    }
}
void failures(){
    const auto f=finite(0,true);rn::ConditionalNormalizerResult sentinel;sentinel.iterations=771;sentinel.log_ratios.fill(991);
    const auto check=[&](const std::vector<Row>& rows,const rn::ConditionalNormalizerSettings& settings,rn::ConditionalNormalizerStatus expected){
        auto output=sentinel;const auto actual=rn::solveConditionalNormalizers(rows,settings,output);
        if(actual!=expected)std::cerr<<"failure control "<<checks<<": status="<<int(actual)<<" expected="<<int(expected)<<'\n';
        require(actual==expected,"wrong failure classification");
        require(output.iterations==771&&output.log_ratios==sentinel.log_ratios,"failed solve published partial normalizer");};
    auto bad=f.rows;bad[0].origin=6;check(bad,{},rn::ConditionalNormalizerStatus::Invalid);
    bad=f.rows;bad[0].log_kernel[0]=NAN;check(bad,{},rn::ConditionalNormalizerStatus::Invalid);
    bad=f.rows;bad[0].log_kernel[1]=INFINITY;check(bad,{},rn::ConditionalNormalizerStatus::Invalid);
    bad=f.rows;bad[0].log_kernel[bad[0].origin]=-INFINITY;check(bad,{},rn::ConditionalNormalizerStatus::Invalid);
    bad=f.rows;bad.erase(std::remove_if(bad.begin(),bad.end(),[](const Row& r){return r.origin==5;}),bad.end());
    check(bad,{},rn::ConditionalNormalizerStatus::Unresolved);check({}, {},rn::ConditionalNormalizerStatus::Invalid);
    bad.clear();for(size_t i=0;i<6;++i){Row r;r.origin=i;r.log_kernel.fill(-INFINITY);r.log_kernel[i]=0;bad.push_back(r);}
    check(bad,{},rn::ConditionalNormalizerStatus::Unresolved);
    bad.clear();for(size_t i=0;i<6;++i){Row r;r.origin=i;r.log_kernel.fill(-1000);r.log_kernel[i]=0;bad.push_back(r);}
    check(bad,{},rn::ConditionalNormalizerStatus::Unresolved);
    rn::ConditionalNormalizerSettings settings;settings.maximum_iterations=0;check(f.rows,settings,rn::ConditionalNormalizerStatus::Invalid);
    settings={};settings.maximum_iterations=1;check(f.rows,settings,rn::ConditionalNormalizerStatus::Unresolved);
    settings={};settings.score_tolerance=NAN;check(f.rows,settings,rn::ConditionalNormalizerStatus::Invalid);
    settings={};settings.minimum_relative_pivot=0;check(f.rows,settings,rn::ConditionalNormalizerStatus::Invalid);
    settings={};settings.minimum_information_pivot=0;check(f.rows,settings,rn::ConditionalNormalizerStatus::Invalid);
    settings={};settings.log_ratio_step_tolerance=0;check(f.rows,settings,rn::ConditionalNormalizerStatus::Invalid);
    std::array<double,6> before;before.fill(771);auto output=before;
    require(!rn::conditionalNormalizerModelMass(sentinel,{.1,.1,.1,.1,.1,.1},output)&&output==before,"invalid prior committed model masses");
}
void additionalTables(){
    for(unsigned kind=3;kind<27;++kind){const auto f=finite(kind,kind%2);rn::ConditionalNormalizerResult result;
        require(rn::solveConditionalNormalizers(f.rows,{},result)==rn::ConditionalNormalizerStatus::Valid,"additional finite table failed");
        for(size_t i=0;i<6;++i)require(std::abs(result.log_ratios[i]-std::log(f.z[i]/f.z[0]))<1e-8,"additional table ratio mismatch");
        moments(f,result);
    }
}
}
int main(){try{exactFinite();failures();additionalTables();
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"exact_finite_normalizers\":true,\"uncertainty_qualified\":false,\"continuous_sampler_connected\":false,\"production_connected\":false}\n";
    return 0;
}catch(const std::exception& e){std::cerr<<"conditional normalizer: "<<e.what()<<'\n';return 1;}}

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

// Independent distribution-level control, not a replay of any held-out state.
// Exact zero mean/unit covariance does not imply Gaussian chi-square content.
// No estimator, intervals or qualification thresholds are modified here.
namespace {
constexpr double pi=3.14159265358979323846;
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
struct Rule{std::vector<double> x,w;};
Rule legendre(unsigned n){
    Rule out;out.x.resize(n);out.w.resize(n);
    for(unsigned k=0;k<(n+1)/2;++k){
        double z=std::cos(pi*(double(k)+.75)/(double(n)+.5)),derivative=0;
        for(unsigned iteration=0;iteration<30;++iteration){
            double a=1,b=0;for(unsigned i=1;i<=n;++i){const double previous=b;b=a;a=((2*double(i)-1)*z*b-(double(i)-1)*previous)/double(i);}
            derivative=double(n)*(z*a-b)/(z*z-1);const double change=a/derivative;z-=change;
            if(std::abs(change)<2e-16)break;
        }
        const double weight=2/((1-z*z)*derivative*derivative);
        out.x[k]=-z;out.x[n-k-1]=z;out.w[k]=out.w[n-k-1]=weight;
    }
    return out;
}
struct Law{
    double small_sd{.5},large_sd{std::sqrt(15.25)},small_weight{.95};
    double density(double x)const{
        const auto pdf=[&](double sd){return std::exp(-.5*x*x/(sd*sd))/(std::sqrt(2*pi)*sd);};
        return small_weight*pdf(small_sd)+(1-small_weight)*pdf(large_sd);
    }
    double absoluteCdf(double radius)const{
        return small_weight*std::erf(radius/(std::sqrt(2.)*small_sd))+(1-small_weight)*std::erf(radius/(std::sqrt(2.)*large_sd));
    }
};
// Smooth angular substitutions cover the ball exactly. z is integrated
// analytically, x/y by deterministic Gauss-Legendre quadrature, not sampling.
double ball(const Law& law,unsigned dimensions,double radius,unsigned knots){
    if(dimensions==1)return law.absoluteCdf(radius);
    const auto rule=legendre(knots);double integral=0;
    for(unsigned i=0;i<knots;++i){
        const double u=rule.x[i]*pi/2,cu=std::cos(u),x=radius*std::sin(u),weight=rule.w[i]*pi/2;
        if(dimensions==2)integral+=weight*radius*cu*law.density(x)*law.absoluteCdf(radius*cu);
        else for(unsigned k=0;k<knots;++k){
            const double v=rule.x[k]*pi/2,cv=std::cos(v),y=radius*cu*std::sin(v),z=radius*cu*cv;
            integral+=weight*rule.w[k]*pi/2*radius*radius*cu*cu*cv*law.density(x)*law.density(y)*law.absoluteCdf(z);
        }
    }
    return integral;
}
double lower(unsigned covered){const double p=double(covered)/200,z=1.6448536269514722;
    return (p+z*z/400-z*std::sqrt(p*(1-p)/200+z*z/(4*200*200)))/(1+z*z/200);}
double passProbability(double true_mass){
    double probability=0;
    for(unsigned k=187;k<=200;++k)probability+=std::exp(std::lgamma(201.)-std::lgamma(double(k)+1)-std::lgamma(201.-k)+
        double(k)*std::log(true_mass)+double(200-k)*std::log1p(-true_mass));
    return probability;
}
}
int main(){try{
    const Law mixture,normal{1,1,.95};
    const double variance=mixture.small_weight*mixture.small_sd*mixture.small_sd+(1-mixture.small_weight)*mixture.large_sd*mixture.large_sd;
    check(std::abs(variance-1)<1e-14,"mixture covariance is not exactly identity");
    const double radii[3]={1.959963984540054,std::sqrt(5.991464547107979),std::sqrt(7.814727903251179)};
    std::vector<double> masses;
    for(unsigned dimensions=1;dimensions<=3;++dimensions){
        const double gaussian=ball(normal,dimensions,radii[dimensions-1],128);
        const double coarse=ball(mixture,dimensions,radii[dimensions-1],64),fine=ball(mixture,dimensions,radii[dimensions-1],128);
        check(std::abs(gaussian-.95)<1e-12,"Gaussian ball control failed");
        check(std::abs(fine-coarse)<1e-10,"mixture quadrature did not converge");
        check(fine>0&&fine<1,"invalid probability mass");masses.push_back(fine);
        std::cout<<"{\"role\":\"independent_tail_region_control\",\"dimensions\":"<<dimensions
            <<",\"exact_unit_covariance\":true,\"gaussian_95_region_actual_mass\":"<<fine
            <<",\"quadrature_difference\":"<<std::abs(fine-coarse)<<",\"actual_holdout_cause_proven\":false}"<<'\n';
    }
    check(masses[0]>.95&&masses[2]<.95&&masses[2]<masses[1],"marginal/joint tail distinction missing");
    check(lower(185)<.90&&lower(187)>=.90,"fixed 200-trial qualification threshold changed");
    const double gaussian_power=passProbability(.95),mixture_power=passProbability(masses[2]);
    check(gaussian_power>0&&gaussian_power<1&&mixture_power>0&&mixture_power<gaussian_power,"qualification power calculation invalid");
    std::cout<<"{\"role\":\"independent_200_trial_power_control\",\"minimum_covered_to_pass\":187,\"observed_frozen_joint_covered\":185"
        <<",\"pass_probability_if_true_mass_0_95\":"<<gaussian_power<<",\"pass_probability_if_independent_mixture_mass\":"<<mixture_power
        <<",\"no_additional_trials_or_heldout_replay\":true,\"actual_holdout_cause_proven\":false}\n";
    std::cout<<"{\"checks\":"<<checks<<",\"thresholds_changed\":false,\"intervals_changed\":false,\"software_admission_passed\":false,\"control_authority\":false}\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

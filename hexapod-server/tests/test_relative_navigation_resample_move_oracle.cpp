#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
namespace {
constexpr size_t count=32;using Vector=std::array<double,count>;using Kernel=std::array<Vector,count>;
struct State {unsigned ancestor,u,v,b1,b2;};
State decode(size_t i){return {unsigned(i>>4),unsigned((i>>3)&1),unsigned((i>>2)&1),unsigned((i>>1)&1),unsigned(i&1)};}
double bernoulli(unsigned bit,double probability){return bit?probability:1-probability;}
double likelihood1(State s){return s.b1?.35:(s.ancestor==s.u?.85:.12)*(s.v?.7:1.);}
double likelihood2(State s){return s.b2?.28:((s.u^s.v)==s.b1?.75:.09)*(s.ancestor?.8:1.);}
struct Law {Vector target{},proposal{},ratio{},raw_likelihood{};};
Law law(){Law out;double total=0;
    for(size_t i=0;i<count;++i){const auto s=decode(i);double z1=0,z2=0;
        for(unsigned bit=0;bit<2;++bit){auto a=s;a.b1=bit;z1+=bernoulli(bit,.15)*likelihood1(a);
            auto b=s;b.b2=bit;z2+=bernoulli(bit,.15)*likelihood2(b);}
        const double process=bernoulli(s.u,.6)*bernoulli(s.v,.35);
        out.proposal[i]=process*bernoulli(s.b1,.15)*likelihood1(s)/z1*bernoulli(s.b2,.15)*likelihood2(s)/z2;
        out.ratio[i]=z1*z2;out.raw_likelihood[i]=likelihood1(s)*likelihood2(s);
        out.target[i]=bernoulli(s.ancestor,.7)*process*bernoulli(s.b1,.15)*bernoulli(s.b2,.15)*out.raw_likelihood[i];total+=out.target[i];}
    for(double& value:out.target)value/=total;
    return out;
}
Kernel transition(const Law& p,bool global=false,bool wrong=false){Kernel out{};
    for(size_t x=0;x<count;++x){double mass=0;
        for(size_t y=0;y<count;++y){if(!global&&decode(x).ancestor!=decode(y).ancestor)continue;
            const double q=p.proposal[y]*(global?bernoulli(decode(y).ancestor,.7):1.);
            const double acceptance=std::min(1.,(wrong?p.raw_likelihood[y]:p.ratio[y])/(wrong?p.raw_likelihood[x]:p.ratio[x]));
            out[x][y]=q*acceptance;mass+=out[x][y];}
        out[x][x]+=1-mass;}
    return out;
}
Vector push(const Vector& weights,const Kernel& kernel){Vector result{};
    for(size_t i=0;i<count;++i)for(size_t j=0;j<count;++j)result[j]+=weights[i]*kernel[i][j];
    return result;}
double difference(const Vector& a,const Vector& b){double result=0;for(size_t i=0;i<count;++i)result=std::max(result,std::abs(a[i]-b[i]));return result;}
size_t checks{};void check(bool good,const char* why){++checks;if(!good)throw std::runtime_error(why);}
void stochastic(const Kernel& k){for(size_t i=0;i<count;++i){double mass=0;for(double x:k[i]){check(x>=-1e-14&&std::isfinite(x),"finite nonnegative transition");mass+=x;}check(std::abs(mass-1)<1e-13,"row normalized");}}
void balance(const Law& p,const Kernel& k){for(size_t i=0;i<count;++i)for(size_t j=0;j<count;++j)
    check(std::abs(p.target[i]*k[i][j]-p.target[j]*k[j][i])<1e-14,"detailed balance against the entire original target");}
}
int main(){try{const auto p=law();const auto local=transition(p),global=transition(p,true),wrong=transition(p,false,true);
    stochastic(local);stochastic(global);stochastic(wrong);balance(p,local);balance(p,global);
    for(size_t i=0;i<count;++i){const auto s=decode(i);check(std::abs(p.target[i]/p.proposal[i]/bernoulli(s.ancestor,.7)/p.ratio[i]-p.target[0]/p.proposal[0]/bernoulli(0,.7)/p.ratio[0])<1e-12,"proposal times predictive-normalizer ratio recovers original target density");}
    check(difference(push(p.target,local),p.target)<1e-14,"invariant local move preserves an UNEQUALLY weighted exact cloud");
    check(difference(push(p.target,global),p.target)<1e-14,"global boundary-refresh move also preserves original target");
    check(difference(push(p.target,wrong),p.target)>1e-4,"raw observation likelihood ratio is wrong for conditionally drawn labels");
    Vector collapsed{};collapsed[0]=1;auto refreshed=push(collapsed,global);double new_boundary_mass=0;
    for(size_t i=16;i<count;++i)new_boundary_mass+=refreshed[i];
    check(new_boundary_mass>0,"a full-target move can restore missing boundary support");
    for(size_t step=0;step<100;++step)collapsed=push(collapsed,local);
    double missing_mass=0;for(size_t i=16;i<count;++i)missing_mass+=collapsed[i];
    check(missing_mass==0,"local window moves cannot restore a lost old boundary, regardless of new path IDs");
    check(difference(collapsed,p.target)>.01,"target invariance alone does not make a reducible kernel convergent from collapsed support");
    std::cout<<"{\"passed\":true,\"checks\":"<<checks<<",\"states\":32,\"production_connected\":false,\"reference_qualified\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<"resample-move oracle: "<<e.what()<<'\n';return 1;}}

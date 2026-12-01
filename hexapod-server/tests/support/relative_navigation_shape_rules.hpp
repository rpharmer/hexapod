#pragma once
#include "relative_navigation_sparse_normal.hpp"
#include <nlohmann/json.hpp>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE quadrature, never a replacement physical prior. All coordinates of
// the original orthogonal input innovations are evaluated at every point.
struct ShapePoint {std::vector<double> input;long double weight{};};
inline size_t shapePointCount(unsigned d,const std::string& rule) {
    if(!d||d>34)return 0;
    if(rule=="spherical")return 2*d;
    if(rule=="sparse1")return 1+2*d;
    if(rule=="sparse2")return 1+4*d+2*d*d;
    if(rule=="sobol128")return 128;
    if(rule=="sobol512")return 512;
    if(rule=="sobol2048")return 2048;
    return 0;
}
inline double shapeNormalQuantile(double probability) {
    if(!std::isfinite(probability)||probability<=0||probability>=1)return NAN;
    double lo=-12,hi=12;
    for(unsigned i=0;i<64;++i){const double mid=.5*(lo+hi),cdf=.5*std::erfc(-mid/std::sqrt(2.));if(cdf<probability)lo=mid;else hi=mid;}
    return .5*(lo+hi);
}
struct ShapeSobolGrid {
    bool valid{};std::vector<std::vector<uint32_t>> words;
    explicit ShapeSobolGrid(const nlohmann::json& raw) {
        try {
            if(raw.at("schema_version")!=1||raw.at("dimensions")!=34||raw.at("base_points")!=1024||raw.at("bits")!=30||
               raw.at("kind")!="fixed_digital_shift_Sobol_words"||raw.at("random_scramble")!=false||
               raw.at("shift_multiplier")!=2654435769ULL)return;
            const auto& data=raw.at("words");if(!data.is_array()||data.size()!=1024)return;
            for(const auto& row:data){if(!row.is_array()||row.size()!=34)return;std::vector<uint32_t> next;
                for(const auto& word:row){if(!word.is_number_unsigned())return;const auto value=word.get<uint64_t>();if(value>=(1ULL<<30))return;next.push_back(uint32_t(value));}words.push_back(std::move(next));}
            valid=true;
        }catch(const std::exception&){valid=false;}
    }
};
inline std::vector<ShapePoint> shapeRule(unsigned d,const std::string& rule,const ShapeSobolGrid* grid=nullptr) {
    const size_t count=shapePointCount(d,rule);if(!count)return {};
    std::vector<ShapePoint> points;
    const auto add=[&](std::vector<double> x,long double w){points.push_back({std::move(x),w});};
    if(rule.starts_with("sobol")) {
        if(!grid||!grid->valid)return {};
        for(size_t k=0;k<count/2;++k){std::vector<double> x(d),negative(d);
            for(unsigned j=0;j<d;++j){const double p=std::ldexp(double(grid->words[k][j])+.5,-30);x[j]=shapeNormalQuantile(p);negative[j]=-x[j];}
            add(std::move(x),1.L/count);add(std::move(negative),1.L/count);}
    } else if(rule=="spherical") {
        for(unsigned j=0;j<d;++j)for(double sign:{-1.,1.}){std::vector<double> x(d);x[j]=sign*std::sqrt(double(d));add(std::move(x),1.L/(2*d));}
    } else {
        const auto axis=[&](double radius,long double weight){for(unsigned j=0;j<d;++j)for(double sign:{-1.,1.}){std::vector<double> x(d);x[j]=sign*radius;add(std::move(x),weight);}};
        if(rule=="sparse1"){add(std::vector<double>(d),1-d/3.L);axis(std::sqrt(3.),1.L/6);}
        else {
            // Algebraically collect the duplicate zero/axis points of the
            // Smolyak level-2 combination. No node/rank is dropped by weight.
            const long double pairs=d*(d-1)/2.L;
            const long double center=d*8.L/15+pairs*4.L/9-d*(d-1)*2.L/3+(d-1)*(d-2.L)/2;
            add(std::vector<double>(d),center);
            axis(std::sqrt(3.),-(static_cast<long double>(d)-1)/18);
            axis(std::sqrt(5-std::sqrt(10.)),(7+2*std::sqrt(10.L))/60);
            axis(std::sqrt(5+std::sqrt(10.)),(7-2*std::sqrt(10.L))/60);
            for(unsigned i=0;i<d;++i)for(unsigned j=i+1;j<d;++j)for(double a:{-1.,1.})for(double b:{-1.,1.}){
                std::vector<double> x(d);x[i]=a*std::sqrt(3.);x[j]=b*std::sqrt(3.);add(std::move(x),1.L/36);}
        }
    }
    return points.size()==count?points:std::vector<ShapePoint>{};
}
struct ShapeQueries {
    bool valid{};long double scale{-INFINITY},mass{},absolute_mass{};std::vector<long double> numerator;
    explicit ShapeQueries(size_t n):numerator(n){}
    bool add(long double weight,double log_likelihood,const std::vector<double>& values) {
        if(!std::isfinite(weight)||!std::isfinite(log_likelihood)||values.size()!=numerator.size())return false;
        for(double x:values)if(!std::isfinite(x)||x<0||x>1)return false;
        if(!weight)return true;
        const long double log=std::log(std::abs(weight))+log_likelihood;
        if(log>scale){const long double f=std::isfinite(scale)?std::exp(scale-log):0;mass*=f;absolute_mass*=f;for(auto& x:numerator)x*=f;scale=log;}
        const long double w=(weight<0?-1:1)*std::exp(log-scale);mass+=w;absolute_mass+=std::abs(w);
        for(size_t i=0;i<values.size();++i)numerator[i]+=w*values[i];
        return true;
    }
    std::vector<double> finish()const {if(!(mass>0)||!std::isfinite(mass))return {};std::vector<double> out;for(auto x:numerator)out.push_back(double(x/mass));return out;}
};
} // namespace test_local::relative_navigation::conditional_likelihood

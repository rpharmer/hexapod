#pragma once
#include "native_physical_observations.hpp"
#include <cstring>

namespace practical_native {
namespace vertical_detail {
// Support of (integral((T-s)*a(s) ds), integral(a(s) ds)) in direction
// (position,speed). The SAME arbitrary measurable a(s) lies in [lower,upper]
// throughout the segment. Maximizing the positive/negative kernel separately
// is exact in real arithmetic; it does not assume constant acceleration.
inline NativeEnclosure accelerationSupport(std::array<double,2> direction,
    NativeEnclosure duration,NativeEnclosure acceleration){
    using namespace geometry_detail;
    const auto scalar=[](double x){return Interval{x,x};};
    const double position=direction[0],speed=direction[1];
    if(position==0)return scalar(speed)*duration*scalar(speed>=0?acceleration.upper:acceleration.lower);
    const auto positiveSquare=[](Interval x){const Interval p{std::max(0.,x.lower),std::max(0.,x.upper)};return p*p;};
    const auto start=scalar(position)*duration+scalar(speed),end=scalar(speed);
    auto positive=(positiveSquare(start)-positiveSquare(end))/scalar(2*position);
    auto negative=(positiveSquare(-end)-positiveSquare(-start))/scalar(2*position);
    // These integrals are nonnegative analytically. Intersecting numerical
    // roundoff with that fact is not an additional physical constraint.
    positive={std::max(0.,positive.lower),std::max(0.,positive.upper)};
    negative={std::max(0.,negative.lower),std::max(0.,negative.upper)};
    return positive*scalar(acceleration.upper)-negative*scalar(acceleration.lower);
}
} // namespace vertical_detail
// Time-aligned fixed half-spaces in (height, vertical velocity). Propagation is an
// OUTER support approximation. It is not a Gaussian, a posterior sampler, or
// independent per-tick sensor noise. Bias intervals may stay fully correlated.
class NativeVerticalSet {
    friend struct NativeVerticalSetReferenceAudit; // independent unit oracle only
    using I=NativeEnclosure;using Point=std::array<I,2>;
    // h +/- T*v at every 10 ms analysis boundary through the unchanged 200 ms
    // replay horizon. This is a numerical representation, not a sensor bound.
    // A 25 ms grid repeatedly interpolated at 10 ms caused avoidable wrapping.
    static constexpr auto directions=[](){
        constexpr std::array<double,20> horizon{.01,.02,.03,.04,.05,.06,.07,.08,.09,.1,.11,.12,.13,.14,.15,.16,.17,.18,.19,.2};
        std::array<std::array<double,2>,84> out{};
        out[0]={1,0};out[1]={-1,0};out[2]={0,1};out[3]={0,-1};
        size_t k=4;for(double t:horizon)for(double x:{1.,-1.})for(double y:{t,-t})out[k++]={x,y};
        return out;
    }();
    static constexpr size_t kDirections=directions.size();
    struct Vertices {std::array<Point,2*kDirections> points{};size_t count{};};
    std::array<double,kDirections> support_{};bool valid_{};
    static I scalar(double value){return {value,value};}
    static I scale(double coefficient,I value){
        using namespace geometry_detail;
        if(coefficient==0)return {0,0};
        if(coefficient==1)return value;
        if(coefficient==-1)return -value;
        if(coefficient>0)return {down(coefficient*value.lower),up(coefficient*value.upper)};
        return {down(coefficient*value.upper),up(coefficient*value.lower)};
    }
    struct FacetCut {double factor{};I inverse{};bool positive{},parallel{};};
    static const auto& facetCuts(){
        static const auto result=[](){
            using namespace geometry_detail;std::array<std::array<FacetCut,kDirections>,kDirections> cuts{};
            for(size_t i=0;i<kDirections;++i)for(size_t j=0;j<kDirections;++j){
                const auto n=directions[i],other=directions[j];const bool free_speed=n[0]!=0;
                auto& cut=cuts[i][j];cut.factor=free_speed?other[0]*n[0]:other[1]*n[1];
                const double nominal=free_speed?other[1]-cut.factor*n[1]:other[0];
                cut.parallel=nominal==0;cut.positive=nominal>0;
                if(!cut.parallel){const I coefficient=free_speed?scalar(other[1])-scale(cut.factor,scalar(n[1])):scalar(other[0]);
                    cut.inverse={down(1/coefficient.upper),up(1/coefficient.lower)};}
            }
            return cuts;
        }();return result;
    }
    static const auto& facetOrder(){
        static const auto result=[](){
            std::array<size_t,kDirections> angular{};for(size_t i=0;i<kDirections;++i)angular[i]=i;
            std::sort(angular.begin(),angular.end(),[](size_t a,size_t b){return std::atan2(directions[a][1],directions[a][0])<std::atan2(directions[b][1],directions[b][0]);});
            std::array<std::array<size_t,kDirections-1>,kDirections> out{};
            for(size_t at=0;at<kDirections;++at){size_t count=0;
                for(size_t distance=1;count<kDirections-1;++distance){
                    out[angular[at]][count++]=angular[(at+distance)%kDirections];
                    if(count<kDirections-1)out[angular[at]][count++]=angular[(at+kDirections-distance)%kDirections];
                }}return out;
        }();return result;
    }
    Vertices enumerateVertices()const{
        using namespace geometry_detail;Vertices out;if(!valid_)return out;
        const auto& cuts=facetCuts();const auto& order=facetOrder();
        // Each nonempty facet is a 1-D interval. Intersect ALL constraints on
        // its free coordinate, retaining BOTH outward endpoint enclosures.
        // Every true extreme point lies on a facet, including point/line sets.
        // O(N^2), rather than O(N^3) pair enumeration + feasibility scans; no
        // epsilon classifier, active-facet guess or truncation of vertices.
        for(size_t i=0;i<kDirections;++i){
            const auto n=directions[i];const bool free_speed=n[0]!=0;
            I lower{-INFINITY,-INFINITY},upper{INFINITY,INFINITY};bool possible=true;
            // Neighbouring normal certificates reject redundant facets early.
            // Every remaining constraint is still checked, with no heuristic
            // omission or tolerance; ordering changes work, not feasible states.
            for(const size_t j:order[i]){
                const auto& cut=cuts[i][j];I rhs;
                if(cut.factor==0)rhs=scalar(support_[j]);
                else if(cut.factor==1||cut.factor==-1){const double value=support_[j]-cut.factor*support_[i];rhs={down(value),up(value)};}
                else rhs=scalar(support_[j])-scale(cut.factor,scalar(support_[i]));
                if(cut.parallel){
                    // All exact parallel pairs here have equal/opposite
                    // stored binary normals. This is NOT a near-zero test.
                    if(rhs.upper<0){possible=false;break;}
                    continue;
                }
                // Monotone multiplication by a precomputed nonzero inverse.
                // Do not form four products or divide again per replay state.
                const I positive_inverse=cut.positive?cut.inverse:-cut.inverse;
                const I numerator=cut.positive?rhs:-rhs;
                const I bound{down(numerator.lower*(numerator.lower>=0?positive_inverse.lower:positive_inverse.upper)),
                    up(numerator.upper*(numerator.upper>=0?positive_inverse.upper:positive_inverse.lower))};
                if(!valid(bound))return {};
                if(cut.positive){upper.lower=std::min(upper.lower,bound.lower);upper.upper=std::min(upper.upper,bound.upper);}
                else{lower.lower=std::max(lower.lower,bound.lower);lower.upper=std::max(lower.upper,bound.upper);}
                if(lower.lower>upper.upper){possible=false;break;}
            }
            if(!possible)continue;
            if(!valid(lower)||!valid(upper))return {};
            for(const I parameter:{lower,upper}){
                const I dependent=free_speed?scale(n[0],scalar(support_[i])-scale(n[1],parameter)):scale(n[1],scalar(support_[i]));
                const Point point=free_speed?Point{dependent,parameter}:Point{parameter,dependent};
                if(!valid(point[0])||!valid(point[1]))return {};
                out.points[out.count++]=point;
            }
        }
        return out;
    }
    const Vertices& vertices()const{
        // Pure geometry memoization, not an evidence/history cache. Retain
        // EVERY possible vertex (including degeneracy), once per worker
        // thread, rather than copying a hull into every replay checkpoint.
        // A full bitwise key prevents hash collisions and signed-zero aliases.
        struct Memo {std::array<double,kDirections> support{};Vertices result{};bool ready{};};
        static thread_local Memo memo;
        static const Vertices empty;
        if(!valid_)return empty;
        if(!memo.ready||std::memcmp(memo.support.data(),support_.data(),sizeof(support_))!=0){
            memo.result=enumerateVertices();memo.support=support_;memo.ready=true;}
        return memo.result;
    }
    static std::array<I,2> boundsFrom(const Vertices& v){
        if(!v.count)return {I{NAN,NAN},I{NAN,NAN}};
        std::array<I,2> out{I{INFINITY,-INFINITY},I{INFINITY,-INFINITY}};
        for(size_t p=0;p<v.count;++p)for(size_t k=0;k<2;++k){out[k].lower=std::min(out[k].lower,v.points[p][k].lower);out[k].upper=std::max(out[k].upper,v.points[p][k].upper);}
        return out;
    }
    static double maximum(const Vertices& vertices,const std::array<I,2>& objective){
        double result=-std::numeric_limits<double>::infinity();
        const auto upperProduct=[](I coefficient,I value){
            if(coefficient.lower==coefficient.upper){const auto c=coefficient.lower;if(c==0)return 0.;if(c==1)return value.upper;if(c==-1)return -value.lower;
                return geometry_detail::up(c*(c>0?value.upper:value.lower));}
            if(coefficient.lower>=0)return geometry_detail::up((value.upper>=0?coefficient.upper:coefficient.lower)*value.upper);
            if(coefficient.upper<=0)return geometry_detail::up((value.lower>=0?coefficient.upper:coefficient.lower)*value.lower);
            return geometry_detail::up(std::max({coefficient.lower*value.lower,coefficient.lower*value.upper,coefficient.upper*value.lower,coefficient.upper*value.upper}));};
        for(size_t i=0;i<vertices.count;++i)result=std::max(result,geometry_detail::up(upperProduct(objective[0],vertices.points[i][0])+upperProduct(objective[1],vertices.points[i][1])));
        return result;
    }
public:
    NativeVerticalSet()=default;
    NativeVerticalSet(I height,I speed){using namespace geometry_detail;if(!valid(height)||!valid(speed))return;
        for(size_t k=0;k<kDirections;++k){support_[k]=(scalar(directions[k][0])*height+scalar(directions[k][1])*speed).upper;if(!std::isfinite(support_[k]))return;}
        valid_=true;
    }
    bool available()const{return valid_&&vertices().count;}
    std::array<I,2> bounds()const{return boundsFrom(vertices());}
    bool constrainHeight(I height){
        if(!geometry_detail::valid(height)||!valid_)return false;
        auto next=*this;next.support_[0]=std::min(next.support_[0],height.upper);next.support_[1]=std::min(next.support_[1],-height.lower);
        if(!next.available())return false;
        *this=next;return true;
    }
    bool constrainSpeed(I speed){
        if(!geometry_detail::valid(speed)||!valid_)return false;
        auto next=*this;next.support_[2]=std::min(next.support_[2],speed.upper);next.support_[3]=std::min(next.support_[3],-speed.lower);
        if(!next.available())return false;
        *this=next;return true;
    }
    bool predict(uint64_t duration_us,I acceleration){
        using namespace geometry_detail;if(!duration_us||duration_us>10000||!valid(acceleration))return false;
        const auto& v=vertices();if(!v.count)return false;
        const double seconds=double(duration_us)/1000000.;const I dt{down(seconds),up(seconds)};
        auto next=*this;
        for(size_t k=0;k<kDirections;++k){const auto n=directions[k];
            const double base=maximum(v,{scalar(n[0]),scalar(n[1])+scalar(n[0])*dt});
            // Retain the integral coupling even when a(t) varies. A line
            // segment assuming constant a would be too small; independent
            // dh/dv boxes were valid but unnecessarily wide.
            next.support_[k]=(scalar(base)+vertical_detail::accelerationSupport(n,dt,acceleration)).upper;
            if(!std::isfinite(next.support_[k]))return false;
        }
        if(!next.available())return false;
        *this=next;return true;
    }
};
} // namespace practical_native

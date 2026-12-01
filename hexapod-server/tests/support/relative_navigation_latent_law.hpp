#pragma once
#include "relative_navigation_gaussian_moments.hpp"
#include <functional>
#include <memory>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE law definition, not a particle bank or a runtime filter. The prior
// is ALWAYS the original independent standard normals. Likelihood factors and
// immutable state maps define its posterior; exported physical moments never
// become another prior. Integrating this law is a separate numerical problem.
// Callbacks must be pure and own immutable data (no references to mutable or
// lifetime-limited state).
class PersistentLatentLaw {
public:
    using Vector=std::vector<double>;
    using Decode=std::function<bool(const Vector&,Vector&)>;
    using LogLikelihood=std::function<bool(const Vector&,double&)>;
    struct Limits {size_t latent=128,factors=128,maps=256,state=64;};
private:
    struct View {size_t dimension{};Decode decode;};
    struct Factor {uint64_t id{};std::shared_ptr<const View> view;LogLikelihood log_likelihood;};
    std::shared_ptr<const View> view_;
    std::vector<Factor> factors_;
    size_t latent_{},maps_{};Limits limits_;double root_error_{};
    static bool finite(const Vector& v){return std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});}
    static bool read(const std::shared_ptr<const View>& view,const Vector& z,Vector& x){
        return view&&view->decode(z,x)&&x.size()==view->dimension&&finite(x);
    }
public:
    PersistentLatentLaw(const TrajectorySquare& covariance,Decode decode,size_t state,Limits limits):limits_(limits){
        if(!state||state>limits.state||!decode||covariance.n>limits.state||covariance.values.size()!=covariance.n*covariance.n)return;
        std::vector<Vector> root;if(!momentRoot(covariance,root,root_error_)||root.size()>limits.latent)return;
        latent_=root.size();const size_t n=covariance.n;
        auto map=[root=std::move(root),n,decode=std::move(decode)](const Vector& z,Vector& x){
            if(z.size()<root.size())return false;
            Vector delta(n);for(size_t j=0;j<root.size();++j)for(size_t i=0;i<n;++i)delta[i]+=root[j][i]*z[j];
            return decode(delta,x);
        };
        auto initial=std::make_shared<const View>(View{state,std::move(map)});Vector zero(latent_),x;
        if(read(initial,zero,x))view_=std::move(initial);
    }
    bool valid()const{return bool(view_);}
    size_t latentDimension()const{return latent_;}
    size_t stateDimension()const{return view_?view_->dimension:0;}
    size_t factorCount()const{return factors_.size();}
    size_t mapCount()const{return maps_;}
    double rootError()const{return root_error_;}
    // Freeze each factor's acquisition-time view. Later cloning, prediction or
    // marginalization cannot reinterpret an old measurement in a newer state.
    bool observe(uint64_t id,LogLikelihood likelihood){
        if(!valid()||!id||!likelihood||factors_.size()>=limits_.factors)return false;
        for(const auto& factor:factors_)if(factor.id==id)return false;
        Vector zero(latent_),x;double value{};
        if(!read(view_,zero,x)||!likelihood(x,value)||!std::isfinite(value))return false;
        factors_.push_back({id,view_,std::move(likelihood)});return true;
    }
    // y=A x+b+L eta, eta independent N(0,I). Rectangular A also implements
    // exact clone/select/marginal views. Hidden latents and old factors remain:
    // removing an output coordinate is NOT replacing its law by a Gaussian.
    // This does not yet implement the nonlinear gyro/attitude trajectory flow.
    bool affine(const std::vector<Vector>& a,const Vector& offset,const TrajectorySquare& noise){
        const size_t output=a.size();
        if(!valid()||!output||output>limits_.state||offset.size()!=output||!finite(offset)||maps_>=limits_.maps||
           noise.n!=output||noise.values.size()!=output*output)return false;
        for(const auto& row:a)if(row.size()!=stateDimension()||!finite(row))return false;
        std::vector<Vector> root;double error=0;if(!momentRoot(noise,root,error)||latent_+root.size()>limits_.latent)return false;
        const auto previous=view_;const size_t old_latent=latent_;
        auto decode=[previous,a,offset,root,old_latent](const Vector& z,Vector& x){
            if(z.size()<old_latent+root.size())return false;
            Vector old;if(!read(previous,z,old))return false;
            x=offset;for(size_t i=0;i<x.size();++i){for(size_t j=0;j<old.size();++j)x[i]+=a[i][j]*old[j];
                for(size_t j=0;j<root.size();++j)x[i]+=root[j][i]*z[old_latent+j];}return true;
        };
        auto next=std::make_shared<const View>(View{output,std::move(decode)});Vector zero(latent_+root.size()),x;
        if(!read(next,zero,x))return false;
        view_=std::move(next);latent_+=root.size();++maps_;root_error_=std::max(root_error_,error);return true;
    }
    // Atomic, read-only evaluation. No discarded samples, re-anchoring,
    // resampling, likelihood clipping or observation-dependent noise.
    bool evaluate(const Vector& z,Vector& state,double& log_likelihood)const{
        if(!valid()||z.size()!=latent_||!finite(z))return false;
        Vector next;if(!read(view_,z,next))return false;
        double total=0;for(const auto& factor:factors_){Vector at;double value{};
            if(!read(factor.view,z,at)||!factor.log_likelihood(at,value)||!std::isfinite(value))return false;
            total+=value;if(!std::isfinite(total))return false;}
        state=std::move(next);log_likelihood=total;return true;
    }
};
}

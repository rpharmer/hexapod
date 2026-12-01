#pragma once
#include "relative_navigation_conditional_trajectory.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY: local tangent Gaussian -> bounded physical-input retraction.
// The chart is identity to first order at its anchor. It is NOT a claim that
// the push-forward of a Gaussian is Gaussian or equals the old additive prior.
class InputRetraction {
    static constexpr size_t stride=11;
    std::vector<double> anchor_;std::vector<ExposureKnot> knots_;
    std::vector<std::pair<double,double>> intervals_;
    std::vector<ExposureKnot> pending_;bool valid_{},joint_{};
    bool jointDecode(const std::vector<double>& tangent,std::vector<double>& physical,TrajectorySquare* derivative)const{
        const size_t n=tangent.size();double gauge=0;std::vector<double> gradient(n);
        const auto gyro=[&](const ExposureKnot& k,size_t at){
            const std::array<double,3> g{k.body_gyro.x-anchor_[at+5],k.body_gyro.y-anchor_[at+6],k.body_gyro.z-anchor_[at+7]};
            double norm=0,d2=0,dot=0;for(size_t j=0;j<3;++j){norm+=g[j]*g[j];d2+=tangent[at+5+j]*tangent[at+5+j];dot+=g[j]*tangent[at+5+j];}
            if(norm>=.25)return false;
            if(d2==0)return true;
            const double root=std::sqrt(dot*dot+d2*(.25-norm));
            const double radius=dot>=0?(dot+root)/d2:(.25-norm)/(root-dot),candidate=1/radius;
            if(candidate>gauge){gauge=candidate;std::fill(gradient.begin(),gradient.end(),0);
                for(size_t j=0;j<3;++j)gradient[at+5+j]=-(g[j]-radius*tangent[at+5+j])/(radius*(radius*d2-dot));}
            return std::isfinite(candidate);
        };
        for(size_t i=0;i<knots_.size();++i){const size_t at=stride*i;if(!gyro(knots_[i],at))return false;
            for(size_t j=0;j<3;++j){const auto [lo,hi]=intervals_[3*i+j];const size_t index=at+8+j;const double d=tangent[index];
                const double slope=d>=0?1/(hi-anchor_[index]):-1/(anchor_[index]-lo),candidate=d*slope;
                if(candidate>gauge){gauge=candidate;std::fill(gradient.begin(),gradient.end(),0);gradient[index]=slope;}}
        }
        const size_t last=stride*(knots_.size()-1);for(const auto& next:pending_)if(next.acquisition_us>knots_.back().acquisition_us&&!gyro(next,last))return false;
        if(!std::isfinite(gauge))return false;
        const double scale=1/std::sqrt(1+gauge*gauge);physical=anchor_;
        for(size_t i=0;i<n;++i){physical[i]+=scale*tangent[i];if(!std::isfinite(physical[i]))return false;}
        if(derivative){*derivative=TrajectorySquare(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)(*derivative)[i][j]=(i==j?scale:0)-scale*scale*scale*gauge*tangent[i]*gradient[j];}
        return true;
    }
public:
    InputRetraction(std::vector<double> anchor,std::vector<ExposureKnot> knots,const std::vector<ExposureKnot>& pending,bool joint=false):anchor_(std::move(anchor)),knots_(std::move(knots)),pending_(pending),joint_(joint){
        if(knots_.empty()||anchor_.size()!=stride*knots_.size()+2)return;
        for(size_t i=0;i<knots_.size();++i){const auto& k=knots_[i];
            const Vec3 g{k.body_gyro.x-anchor_[stride*i+5],k.body_gyro.y-anchor_[stride*i+6],k.body_gyro.z-anchor_[stride*i+7]};
            if(!std::isfinite(vecNorm(g))||vecNorm(g)>=.5)return;
            for(size_t j=0;j<3;++j){const double value=j==0?k.height_m:j==1?k.roll:k.pitch;
                const double lower=j==0?.08:-.3,upper=j==0?6:.3;double lo=value-upper,hi=value-lower;
                if(i+1==knots_.size())for(const auto& next:pending)if(next.acquisition_us>k.acquisition_us){const double v=j==0?next.height_m:j==1?next.roll:next.pitch;lo=std::max(lo,v-upper);hi=std::min(hi,v-lower);}
                const double center=anchor_[stride*i+8+j];if(!std::isfinite(center)||center<=lo||center>=hi)return;
                intervals_.push_back({lo,hi});
            }
        }valid_=true;
    }
    bool valid()const{return valid_;}
    bool decode(const std::vector<double>& tangent,std::vector<double>& physical,TrajectorySquare* derivative=nullptr)const{
        if(!valid_||tangent.size()!=anchor_.size())return false;
        const size_t n=tangent.size();physical=anchor_;
        for(double value:tangent)if(!std::isfinite(value))return false;
        if(joint_)return jointDecode(tangent,physical,derivative);
        if(derivative){*derivative=TrajectorySquare(n);for(size_t i=0;i<n;++i)(*derivative)[i][i]=1;}
        for(size_t j=0;j<n;++j){if(!std::isfinite(tangent[j]))return false;physical[j]+=tangent[j];}
        for(size_t i=0;i<knots_.size();++i){const size_t at=stride*i;const auto& k=knots_[i];
            const std::array<double,3> g{k.body_gyro.x-anchor_[at+5],k.body_gyro.y-anchor_[at+6],k.body_gyro.z-anchor_[at+7]};
            double norm=0;for(double v:g)norm+=v*v;const double root=std::sqrt(.25-norm);
            std::array<double,3> u0{},u{};std::array<std::array<double,3>,3> inverse{};
            for(size_t a=0;a<3;++a)u0[a]=g[a]/root;
            const double t0=.5/root;
            for(size_t a=0;a<3;++a){u[a]=u0[a];for(size_t b=0;b<3;++b){inverse[a][b]=t0/.5*((a==b?1.:0.)+u0[a]*u0[b]);u[a]-=inverse[a][b]*tangent[at+5+b];}}
            double length=1;for(double v:u)length+=v*v;const double t=std::sqrt(length);if(!std::isfinite(t))return false;
            const std::array<double,3> nominal{k.body_gyro.x,k.body_gyro.y,k.body_gyro.z};
            for(size_t a=0;a<3;++a){physical[at+5+a]=tangent[at+5]==0&&tangent[at+6]==0&&tangent[at+7]==0?anchor_[at+5+a]:nominal[a]-.5*u[a]/t;
                if(derivative)for(size_t b=0;b<3;++b){double value=0;for(size_t c=0;c<3;++c)value+=.5/t*((a==c?1.:0.)-u[a]*u[c]/length)*inverse[c][b];(*derivative)[at+5+a][at+5+b]=value;}}
            for(size_t j=0;j<3;++j){const auto [lo,hi]=intervals_[3*i+j];const size_t index=at+8+j;const double center=anchor_[index],width=hi-lo,d=(center-lo)*(hi-center)/width;
                const double z=std::log(center-lo)-std::log(hi-center)+tangent[index]/d;
                if(!std::isfinite(z))return false;
                const double e=std::exp(-std::abs(z));
                physical[index]=tangent[index]==0?center:z>=0?hi-width*e/(1+e):lo+width*e/(1+e);
                if(derivative)(*derivative)[index][index]=width*e/((1+e)*(1+e)*d);
            }
        }return true;
    }
    static TrajectorySquare transport(const TrajectorySquare& covariance,const TrajectorySquare& derivative){const size_t n=covariance.n;TrajectorySquare cross(n),out(n);
        for(size_t i=0;i<n;++i)for(size_t k=0;k<n;++k)if(derivative[i][k]!=0)for(size_t j=0;j<n;++j)cross[i][j]+=derivative[i][k]*covariance[k][j];
        for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double v=0;for(size_t k=0;k<n;++k)if(derivative[j][k]!=0)v+=cross[i][k]*derivative[j][k];out[i][j]=out[j][i]=v;}
        return out;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood

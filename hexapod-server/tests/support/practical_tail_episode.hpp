#pragma once
#include "practical_tail_density.hpp"

namespace practical_local::tail {
// Unit-independent coordinate transform for a FIXED conformal score. Neither
// this transform nor calibration claims that a temporal filter is Gaussian or
// has this reference density. The existing covariance/interval is not changed.
inline std::optional<Vector> standardizedError(const Vector& error,const Matrix& covariance){
    Matrix l{};Vector z{};
    for(double x:error)if(!std::isfinite(x))return std::nullopt;
    for(size_t i=0;i<3;++i)for(size_t k=0;k<=i;++k){
        if(!std::isfinite(covariance[i][k])||!std::isfinite(covariance[k][i])||covariance[i][k]!=covariance[k][i])return std::nullopt;
        double value=covariance[i][k];for(size_t q=0;q<k;++q)value-=l[i][q]*l[k][q];
        if(i==k){if(!(value>0)||!std::isfinite(value))return std::nullopt;l[i][k]=std::sqrt(value);}
        else l[i][k]=value/l[k][k];
    }
    for(size_t i=0;i<3;++i){double value=error[i];for(size_t k=0;k<i;++k)value-=l[i][k]*z[k];z[i]=value/l[i][i];if(!std::isfinite(z[i]))return std::nullopt;}
    return z;
}
inline std::optional<AffineLaw> standardizedLaw(const Density& reference){
    if(!reference.valid())return std::nullopt;auto law=reference.law();
    for(size_t k=0;k<law.count;++k){const auto column=standardizedError(law.columns[k],reference.covariance());if(!column)return std::nullopt;law.columns[k]=*column;}
    return law;
}
inline std::optional<double> episodeScore(const Density& fixed_shape,const Vector& error,const Matrix& covariance){
    const auto z=standardizedError(error,covariance);if(!z)return std::nullopt;
    const auto density=fixed_shape.logDensity(*z);if(!density)return std::nullopt;return -*density;
}
} // namespace practical_local::tail

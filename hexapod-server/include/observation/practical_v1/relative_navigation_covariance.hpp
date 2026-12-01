// Versioned observation-only copy of the frozen block-v1 processing kernel.
// Original files/qualification remain immutable. Only namespaces are relocated;
// historical test-local comments below describe the preserved synthetic scope.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
namespace practical_observation_v1::covariance_detail {
// Shared pivoted PSD check for fixed and bounded dynamic test covariances.
// No jitter, clipping, diagonal repair or change to the element tolerance.
// Destructive scratch-only kernel. Never pass a committed covariance here.
template<class Matrix>bool covariancePsdInPlace(Matrix& remainder,size_t n){
    double scale=1;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){
        if(!std::isfinite(remainder[i][j])||std::abs(remainder[i][j]-remainder[j][i])>1e-10)return false;
        scale=std::max(scale,std::abs(remainder[i][j]));
    }
    const double epsilon=scale*1e-12;
    for(size_t k=0;k<n;++k){
        size_t pivot=k;
        for(size_t i=k;i<n;++i){
            if(remainder[i][i]<-epsilon)return false;
            if(remainder[i][i]>remainder[pivot][pivot])pivot=i;
        }
        if(remainder[pivot][pivot]<=epsilon){
            for(size_t i=k;i<n;++i)for(size_t j=k;j<n;++j)if(std::abs(remainder[i][j])>epsilon)return false;
            return true;
        }
        // Swap elements, rather than row objects: supports array and row-view matrices.
        for(size_t j=0;j<n;++j)std::swap(remainder[k][j],remainder[pivot][j]);
        for(size_t i=0;i<n;++i)std::swap(remainder[i][k],remainder[i][pivot]);
        for(size_t i=k+1;i<n;++i)for(size_t j=i;j<n;++j){
            remainder[i][j]-=remainder[i][k]*remainder[j][k]/remainder[k][k];
            remainder[j][i]=remainder[i][j];
        }
    }
    return true;
}
template<class Matrix>bool covariancePsd(Matrix remainder,size_t n){
    return covariancePsdInPlace(remainder,n);
}
}

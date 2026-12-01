#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <stdexcept>
#include <vector>
#include "relative_navigation_covariance.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Bounded value storage for the test-local conditional motion kernel. Logical
// sizes retain every dimension check of the dynamic representation. Capacity
// violations fail explicitly; there is no truncation or fallback allocation.
template<class T,size_t Capacity>class InlineMotionBuffer {
    std::array<T,Capacity> storage_;size_t size_{};
public:
    using iterator=T*;using const_iterator=const T*;
    InlineMotionBuffer()=default;
    InlineMotionBuffer(const InlineMotionBuffer& other):size_(other.size_){std::copy(other.begin(),other.end(),begin());}
    InlineMotionBuffer& operator=(const InlineMotionBuffer& other){if(this!=&other){std::copy(other.begin(),other.end(),begin());size_=other.size_;}return *this;}
    size_t size()const{return size_;}bool empty()const{return size_==0;}
    iterator begin(){return storage_.data();}iterator end(){return begin()+size_;}
    const_iterator begin()const{return storage_.data();}const_iterator end()const{return begin()+size_;}
    T* data(){return storage_.data();}const T* data()const{return storage_.data();}
    T& operator[](size_t i){return storage_[i];}const T& operator[](size_t i)const{return storage_[i];}
    T& front(){return storage_[0];}const T& front()const{return storage_[0];}
    T& back(){return storage_[size_-1];}const T& back()const{return storage_[size_-1];}
    void resize(size_t count){if(count>Capacity)throw std::length_error("inline motion capacity exceeded");
        if(count>size_)std::fill(begin()+size_,begin()+count,T{});
        size_=count;}
    void push_back(const T& value){if(size_==Capacity)throw std::length_error("inline motion capacity exceeded");storage_[size_++]=value;}
    iterator erase(iterator at){const size_t index=size_t(at-begin());if(index>=size_)throw std::out_of_range("inline motion erase");
        std::move(begin()+index+1,end(),begin()+index);--size_;return begin()+index;}
    void assign(size_t count,const T& value){if(count>Capacity)throw std::length_error("inline motion capacity exceeded");
        std::fill_n(begin(),count,value);size_=count;}
    template<class Iterator>void assign(Iterator first,Iterator last){const auto count=std::distance(first,last);
        if(count<0||size_t(count)>Capacity)throw std::length_error("inline motion capacity exceeded");
        std::copy(first,last,begin());size_=size_t(count);}
    InlineMotionBuffer& operator=(const std::vector<T>& source){assign(source.begin(),source.end());return *this;}
    bool operator==(const InlineMotionBuffer& other)const{return size_==other.size_&&std::equal(begin(),end(),other.begin());}
};
struct InlineMotionSquare {
    size_t n{};InlineMotionBuffer<double,256> values;
    InlineMotionSquare()=default;
    explicit InlineMotionSquare(size_t count):n(count){if(count>16)throw std::length_error("inline covariance dimension exceeded");values.assign(count*count,0.);}
    template<class Square>InlineMotionSquare& operator=(const Square& other){
        if(other.n>16||other.values.size()!=other.n*other.n)throw std::length_error("inline covariance dimension mismatch");
        n=other.n;values.assign(other.values.begin(),other.values.end());return *this;}
    double* operator[](size_t i){return values.data()+i*n;}const double* operator[](size_t i)const{return values.data()+i*n;}
};
} // namespace test_local::relative_navigation::conditional_likelihood

namespace test_local::relative_navigation::detail {
// Same pivoting, tolerance and multiply/divide order as the shared oracle.
// A copied pivot column removes aliasing/strided loads and permits independent
// upper-row SIMD updates. No reciprocal approximation or relaxed PSD test.
template<>inline bool covariancePsdInPlace<conditional_likelihood::InlineMotionSquare>(
        conditional_likelihood::InlineMotionSquare& remainder,size_t n){
    if(n!=remainder.n||n>16||remainder.values.size()!=n*n)return false;
    double scale=1;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){
        if(!std::isfinite(remainder[i][j])||std::abs(remainder[i][j]-remainder[j][i])>1e-10)return false;
        scale=std::max(scale,std::abs(remainder[i][j]));}
    const double epsilon=scale*1e-12;
    for(size_t k=0;k<n;++k){size_t pivot=k;
        for(size_t i=k;i<n;++i){if(remainder[i][i]<-epsilon)return false;
            if(remainder[i][i]>remainder[pivot][pivot])pivot=i;}
        if(remainder[pivot][pivot]<=epsilon){
            for(size_t i=k;i<n;++i)for(size_t j=k;j<n;++j)if(std::abs(remainder[i][j])>epsilon)return false;
            return true;}
        for(size_t j=0;j<n;++j)std::swap(remainder[k][j],remainder[pivot][j]);
        for(size_t i=0;i<n;++i)std::swap(remainder[i][k],remainder[i][pivot]);
        std::array<double,16> column;for(size_t j=k+1;j<n;++j)column[j]=remainder[j][k];
        const double diagonal=remainder[k][k];
        for(size_t i=k+1;i<n;++i){auto* row=remainder[i];const double x=column[i];
            #if defined(__GNUC__)
            #pragma GCC ivdep
            #endif
            for(size_t j=i;j<n;++j)row[j]-=x*column[j]/diagonal;
            for(size_t j=i;j<n;++j)remainder[j][i]=row[j];}
    }
    return true;
}
} // namespace test_local::relative_navigation::detail

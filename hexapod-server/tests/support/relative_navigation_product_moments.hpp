#pragma once
#include "relative_navigation_product_bounds.hpp"
#include <utility>

namespace test_local::relative_navigation::product_bounds {
// Bounded conditional-error factor moments. Given persistent z~N(0,I_2),
// error=c*z+e0+z0*e1+z1*e2. The three e vectors are jointly Gaussian and
// independent of z. Keep all nine Gram blocks; never whiten the products.
struct Dense {
    size_t n=0;std::vector<double> values;
    explicit Dense(size_t dimension=0):n(dimension),values(n*n){}
    double* operator[](size_t i){return values.data()+n*i;}
    const double* operator[](size_t i)const{return values.data()+n*i;}
};
struct ProductMoments {
    using Pair=std::array<double,2>;
    using Rows=std::vector<std::vector<std::pair<size_t,double>>>;
    size_t n=0;std::vector<Pair> mean;
    std::array<Dense,9> gram;
    explicit ProductMoments(size_t dimension=0):n(dimension),mean(n){for(auto& block:gram)block=Dense(n);}
    double& at(size_t a,size_t i,size_t b,size_t j){return gram[3*a+b][i][j];}
    double at(size_t a,size_t i,size_t b,size_t j)const{return gram[3*a+b][i][j];}
    void symmetric(size_t a,size_t i,size_t b,size_t j,double value){at(a,i,b,j)=at(b,j,a,i)=value;}
    double covariance(size_t i,size_t j)const{
        return mean[i][0]*mean[j][0]+mean[i][1]*mean[j][1]+at(0,i,0,j)+at(1,i,1,j)+at(2,i,2,j);
    }
    Marginal marginal(size_t i)const{
        Marginal m;m.c=mean[i];m.v0=at(0,i,0,i);m.cross={at(1,i,0,i),at(2,i,0,i)};
        m.gram={{{at(1,i,1,i),at(1,i,2,i)},{at(2,i,1,i),at(2,i,2,i)}}};return m;
    }
    // Append one clone BEFORE the unchanged parameter block. rows maps its
    // components to the old state; q contains joint coefficient-process noise.
    ProductMoments append(size_t active,const Rows& rows,const ProductMoments& q)const{
        const size_t d=rows.size();ProductMoments out(n+d);
        const auto map=[&](size_t i){return i<active?i:i+d;};
        for(size_t i=0;i<n;++i)out.mean[map(i)]=mean[i];
        for(size_t i=0;i<d;++i)for(const auto& [k,weight]:rows[i])for(size_t a=0;a<2;++a)out.mean[active+i][a]+=weight*mean[k][a];
        for(size_t a=0;a<3;++a)for(size_t b=0;b<3;++b){
            for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)out.at(a,map(i),b,map(j))=at(a,i,b,j);
            for(size_t i=0;i<d;++i)for(size_t j=0;j<n;++j){double value=0;
                for(const auto& [k,weight]:rows[i])value+=weight*at(a,k,b,j);
                out.symmetric(a,active+i,b,map(j),value);
            }
        }
        for(size_t a=0;a<3;++a)for(size_t b=a;b<3;++b)for(size_t i=0;i<d;++i)for(size_t j=(a==b?i:0);j<d;++j){
            double value=q.at(a,i,b,j);
            for(const auto& [k,wi]:rows[i])for(const auto& [l,wj]:rows[j])value+=wi*at(a,k,b,l)*wj;
            out.symmetric(a,active+i,b,active+j,value);
        }
        return out;
    }
    void removeFirst(size_t count){
        ProductMoments out(n-count);
        for(size_t i=0;i<out.n;++i){out.mean[i]=mean[count+i];
            for(size_t j=0;j<out.n;++j)for(size_t a=0;a<3;++a)for(size_t b=0;b<3;++b)out.at(a,i,b,j)=at(a,count+i,b,count+j);}
        *this=std::move(out);
    }
    void update(const std::vector<Pair>& gain,const std::vector<Pair>& h,const std::array<Pair,2>& camera){
        std::array<Pair,2> hm{};
        for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t z=0;z<2;++z)hm[a][z]+=h[i][a]*mean[i][z];
        auto next_mean=mean;
        for(size_t i=0;i<n;++i)for(size_t z=0;z<2;++z)for(size_t a=0;a<2;++a)next_mean[i][z]-=gain[i][a]*hm[a][z];
        // Factor-form Joseph, two sparse rank-two multiplications. No cubic
        // transform, covariance downdate, symmetrization repair or jitter.
        std::array<std::vector<Pair>,9> ph,left_h;
        std::array<Dense,9> left;
        for(size_t block=0;block<9;++block){ph[block].resize(n);left_h[block].resize(n);left[block]=Dense(n);
            for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)for(size_t a=0;a<2;++a)ph[block][i][a]+=gram[block][i][j]*h[j][a];}
        for(size_t s=0;s<3;++s)for(size_t t=0;t<3;++t){const size_t block=3*s+t,transpose=3*t+s;
            for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){double value=gram[block][i][j];
                for(size_t a=0;a<2;++a)value-=gain[i][a]*ph[transpose][j][a];
                left[block][i][j]=value;for(size_t a=0;a<2;++a)left_h[block][i][a]+=value*h[j][a];}
        }
        for(size_t s=0;s<3;++s)for(size_t t=s;t<3;++t)for(size_t i=0;i<n;++i)for(size_t j=(s==t?i:0);j<n;++j){
            const size_t block=3*s+t;double value=left[block][i][j];
            for(size_t a=0;a<2;++a){value-=left_h[block][i][a]*gain[j][a];
                if(s==0&&t==0)for(size_t b=0;b<2;++b)value+=gain[i][a]*camera[a][b]*gain[j][b];}
            symmetric(s,i,t,j,value);
        }
        mean=std::move(next_mean);
    }
};
} // namespace test_local::relative_navigation::product_bounds

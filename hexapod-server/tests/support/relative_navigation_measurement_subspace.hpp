#pragma once
#include "relative_navigation_collapsed_motion.hpp"
#include "relative_navigation_local_mixture_batch.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE algebra only. Right Householder rotations of A retain min(rows, D)
// coordinates, even for redundant/near-dependent rows. There is NO singular
// value cutoff: harmless likelihood-null coordinates can stay in z. This
// conservative fixed-width chart avoids classifying a small physical direction
// as zero, and still gives the planned 2*raw-packet upper bound.
struct MeasurementSubspace {
    bool valid{};std::string reason;
    size_t motion_dimension{},retained_dimension{},zero_reflectors{};
    TrajectorySquare rotation;
    std::vector<std::vector<double>> measurement_rows;
    std::array<std::vector<double>,6> output_rows;
    std::array<std::array<double,6>,6> null_covariance{};
    double orthogonality_error{},measurement_null_error{},reconstruction_error{};
    std::vector<uint64_t> packet_ids;
    CollapsedMotionPoint original;
};
inline MeasurementSubspace measurementSubspace(const CollapsedMotionPoint& point){
    MeasurementSubspace out;
    if(!validMotionPoint(point)){out.reason="invalid_original_motion_point";return out;}
    const size_t d=point.output_rows[0].size(),rows=2*point.packets.size(),r=std::min(d,rows);
    if(d>512){out.reason="measurement_subspace_dimension_limit";return out;}
    out.motion_dimension=d;out.retained_dimension=r;out.rotation=TrajectorySquare(d);
    for(size_t i=0;i<d;++i)out.rotation[i][i]=1;
    std::vector<std::vector<double>> a;
    for(const auto& packet:point.packets){
        if(!packet.sequence||std::find(out.packet_ids.begin(),out.packet_ids.end(),packet.sequence)!=out.packet_ids.end()){
            out.reason="measurement_subspace_duplicate_ID";return out;}
        out.packet_ids.push_back(packet.sequence);
        for(const auto& row:packet.h)a.push_back(row);}
    for(const auto& row:point.output_rows)if(row.size()!=d){out.reason="measurement_subspace_output_dimension";return out;}
    for(const auto& row:a)if(row.size()!=d){out.reason="measurement_subspace_packet_dimension";return out;}
    auto reduced=a;
    for(size_t k=0;k<r;++k){
        size_t pivot=k;double largest=0;
        for(size_t row=k;row<rows;++row){double norm=0;for(size_t col=k;col<d;++col)norm=std::hypot(norm,reduced[row][col]);
            if(!std::isfinite(norm)){out.reason="measurement_subspace_nonfinite_row";return out;}
            if(norm>largest){largest=norm;pivot=row;}}
        if(largest==0){++out.zero_reflectors;continue;}
        std::swap(reduced[k],reduced[pivot]);std::vector<double> v(d-k);
        // Scale first, so neither a tiny nor huge row is squared/underflowed.
        for(size_t j=k;j<d;++j)v[j-k]=reduced[k][j]/largest;
        v[0]+=std::copysign(1.,v[0]);double norm=0;for(double x:v)norm=std::hypot(norm,x);
        for(double& x:v)x/=norm;
        for(auto& row:reduced){long double dot=0;for(size_t j=k;j<d;++j)dot+=static_cast<long double>(row[j])*v[j-k];
            for(size_t j=k;j<d;++j)row[j]-=2*double(dot)*v[j-k];}
        for(size_t i=0;i<d;++i){long double dot=0;for(size_t j=k;j<d;++j)dot+=static_cast<long double>(out.rotation[i][j])*v[j-k];
            for(size_t j=k;j<d;++j)out.rotation[i][j]-=2*double(dot)*v[j-k];}
    }
    const auto project=[&](const std::vector<double>& row){std::vector<double> result(d);
        for(size_t j=0;j<d;++j){long double v=0;for(size_t k=0;k<d;++k)v+=static_cast<long double>(row[k])*out.rotation[k][j];result[j]=double(v);}return result;};
    double scale=1;
    for(const auto& row:a){auto projected=project(row);for(double x:row)scale=std::max(scale,std::abs(x));
        for(size_t j=r;j<d;++j)out.measurement_null_error=std::max(out.measurement_null_error,std::abs(projected[j]));
        projected.resize(r);out.measurement_rows.push_back(std::move(projected));}
    std::array<std::vector<double>,6> full_output;
    for(size_t i=0;i<6;++i){full_output[i]=project(point.output_rows[i]);out.output_rows[i]=full_output[i];out.output_rows[i].resize(r);}
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j){long double v=0;
        for(size_t k=r;k<d;++k)v+=static_cast<long double>(full_output[i][k])*full_output[j][k];
        out.null_covariance[i][j]=double(v);}
    for(size_t i=0;i<d;++i)for(size_t j=0;j<d;++j){long double dot=0;
        for(size_t k=0;k<d;++k)dot+=static_cast<long double>(out.rotation[k][i])*out.rotation[k][j];
        out.orthogonality_error=std::max(out.orthogonality_error,std::abs(double(dot)-double(i==j)));}
    for(size_t i=0;i<a.size();++i)for(size_t j=0;j<d;++j){long double value=0;
        for(size_t k=0;k<r;++k)value+=static_cast<long double>(out.measurement_rows[i][k])*out.rotation[j][k];
        out.reconstruction_error=std::max(out.reconstruction_error,std::abs(double(value)-a[i][j]));}
    const double tol=128*std::max<size_t>(1,d)*std::numeric_limits<double>::epsilon();
    out.valid=std::isfinite(out.orthogonality_error)&&std::isfinite(out.measurement_null_error)&&std::isfinite(out.reconstruction_error)&&
        out.orthogonality_error<=tol&&out.measurement_null_error<=tol*scale&&out.reconstruction_error<=tol*scale;
    for(const auto& row:out.null_covariance)for(double x:row)out.valid=out.valid&&std::isfinite(x);
    if(out.valid)out.original=point;
    out.reason=out.valid?"orthogonal_fixed_width_no_rank_truncation":"measurement_subspace_algebra_failed";return out;
}
struct MeasurementSubspaceEvaluation {
    bool valid{};double log_likelihood{},log_standard_prior{};
    std::array<double,15> mean{};
    std::array<std::array<double,6>,6> covariance{};
    std::vector<Pair> predictions;
    std::vector<double> fault_responsibilities;
};
inline MeasurementSubspaceEvaluation evaluateMeasurementSubspace(const MeasurementSubspace& basis,const FaultModel& law,
        const std::vector<double>& z){
    const auto& point=basis.original; // owns its input/node-specific chart; no stale external point can be substituted
    MeasurementSubspaceEvaluation out;
    if(!point.valid||!basis.valid||z.size()!=basis.retained_dimension||!law.declared||basis.packet_ids.size()!=point.packets.size()||
            basis.measurement_rows.size()!=2*point.packets.size())return out;
    out.mean=point.baseline;out.covariance=basis.null_covariance;
    out.log_standard_prior=-.5*z.size()*std::log(2*shared_coverage::pi);
    for(double x:z){if(!std::isfinite(x))return out;out.log_standard_prior-=.5*x*x;}
    for(size_t a=0;a<6;++a)for(size_t j=0;j<z.size();++j)out.mean[a]+=basis.output_rows[a][j]*z[j];
    for(size_t i=0;i<point.packets.size();++i){const auto& packet=point.packets[i];
        if(packet.sequence!=basis.packet_ids[i])return out;
        Pair predicted=packet.offset;
        for(size_t a=0;a<2;++a)for(size_t j=0;j<z.size();++j)predicted[a]+=basis.measurement_rows[2*i+a][j]*z[j];
        const auto mixture=localMixture({predicted[0]-packet.observed[0],predicted[1]-packet.observed[1]},packet.camera,law.covariance,law.probability);
        if(!mixture.valid)return out;
        out.predictions.push_back(predicted);out.fault_responsibilities.push_back(mixture.bad_probability);out.log_likelihood+=mixture.log_density;}
    out.valid=std::isfinite(out.log_likelihood)&&std::isfinite(out.log_standard_prior);
    for(double x:out.mean)out.valid=out.valid&&std::isfinite(x);
    return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood

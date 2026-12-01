#pragma once
#include "relative_navigation_collapsed_motion.hpp"
#include <nlohmann/json.hpp>
#include <iomanip>
#include <sstream>
#include <set>

namespace test_local::relative_navigation::conditional_likelihood {
// Offline, inspectable conditional problem. FNV is an accidental-corruption
// checksum, NOT a cryptographic identity. All 64-bit IDs use decimal strings.
inline std::string faultFixtureChecksum(const nlohmann::json& payload){
    uint64_t hash=14695981039346656037ULL;for(unsigned char c:payload.dump()){hash^=c;hash*=1099511628211ULL;}
    std::ostringstream out;out<<std::hex<<std::setfill('0')<<std::setw(16)<<hash;return out.str();
}
inline nlohmann::json encodeFaultPoint(const CollapsedMotionPoint& point){
    using Json=nlohmann::json;Json packets=Json::array(),covariance=Json::array();
    for(const auto& packet:point.packets)packets.push_back({{"sequence",std::to_string(packet.sequence)},{"observed",packet.observed},{"offset",packet.offset},{"camera",packet.camera},{"h",packet.h}});
    for(size_t i=0;i<point.joint_covariance.n;++i){std::vector<double> row(i+1);for(size_t j=0;j<=i;++j)row[j]=point.joint_covariance[i][j];covariance.push_back(row);}
    return {{"baseline",point.baseline},{"packets",packets},{"output_rows",point.output_rows},{"joint_mean",point.joint_mean},{"joint_covariance_lower",covariance},{"log_input_density_correction",point.log_input_density_correction},{"input_null_error",point.input_null_error}};
}
inline bool decodeFaultPoint(const nlohmann::json& json,CollapsedMotionPoint& result,std::string& reason){
    try{
        CollapsedMotionPoint point;point.baseline=json.at("baseline").get<std::array<double,15>>();point.output_rows=json.at("output_rows").get<std::array<std::vector<double>,6>>();
        const size_t rank=point.output_rows[0].size();if(rank>512)throw std::runtime_error("motion rank exceeds model capacity");
        std::vector<std::vector<double>> rows(point.output_rows.begin(),point.output_rows.end());
        for(const auto& row:rows){if(row.size()!=rank)throw std::runtime_error("output row dimensions");for(double x:row)if(!std::isfinite(x))throw std::runtime_error("nonfinite output row");}
        std::set<uint64_t> identities;
        for(const auto& value:json.at("packets")){
            CollapsedMotionPoint::Packet packet;const auto id=value.at("sequence").get<std::string>();size_t end=0;packet.sequence=std::stoull(id,&end);
            if(std::to_string(packet.sequence)!=id||end!=id.size()||!identities.insert(packet.sequence).second)throw std::runtime_error("noncanonical or duplicate packet ID");
            packet.observed=value.at("observed").get<Pair>();packet.offset=value.at("offset").get<Pair>();packet.camera=value.at("camera").get<Noise>();packet.h=value.at("h").get<std::array<std::vector<double>,2>>();
            for(size_t a=0;a<2;++a){if(!std::isfinite(packet.offset[a])||packet.h[a].size()!=rank)throw std::runtime_error("packet row dimensions");for(double x:packet.h[a])if(!std::isfinite(x))throw std::runtime_error("nonfinite packet row");rows.push_back(packet.h[a]);}
            point.packets.push_back(std::move(packet));
        }
        const size_t n=6+2*point.packets.size();if(point.packets.size()>64)throw std::runtime_error("packet capacity");
        point.joint_mean=json.at("joint_mean").get<std::vector<double>>();point.joint_covariance=TrajectorySquare(n);const auto& covariance=json.at("joint_covariance_lower");
        if(covariance.size()!=n||point.joint_mean.size()!=n)throw std::runtime_error("joint dimensions");
        for(size_t i=0;i<n;++i){if(!covariance.at(i).is_array()||covariance.at(i).size()!=i+1)throw std::runtime_error("covariance dimensions");
            const double expected_mean=i<6?point.baseline[i]:point.packets[(i-6)/2].offset[(i-6)%2];if(point.joint_mean[i]!=expected_mean)throw std::runtime_error("mean/offset mismatch");
            for(size_t j=0;j<=i;++j){const double value=covariance.at(i).at(j).get<double>();double gram=0;for(size_t k=0;k<rank;++k)gram+=rows[i][k]*rows[j][k];
                if(!std::isfinite(value)||std::abs(value-gram)>1e-12*(1+std::abs(gram)))throw std::runtime_error("Gaussian Gram/covariance mismatch");
                point.joint_covariance[i][j]=point.joint_covariance[j][i]=value;}}
        point.log_input_density_correction=json.at("log_input_density_correction").get<double>();point.input_null_error=json.at("input_null_error").get<double>();point.valid=true;
        if(!std::isfinite(point.log_input_density_correction)||!std::isfinite(point.input_null_error)||!validMotionPoint(point))throw std::runtime_error("invalid conditional point");
        result=std::move(point);reason="validated";return true;
    }catch(const std::exception& e){reason=e.what();return false;}
}
struct FrozenFaultProblems {bool valid{};std::string reason;FaultModel faults;std::vector<CollapsedMotionPoint> points;std::vector<std::string> locations;};
inline FrozenFaultProblems decodeFaultFixture(const nlohmann::json& document){
    FrozenFaultProblems out;try{
        const auto& p=document.at("payload");if(document.at("checksum_fnv1a64").get<std::string>()!=faultFixtureChecksum(p))throw std::runtime_error("fixture checksum mismatch");
        if(p.at("schema_version")!=1||p.at("kind")!="original_fixed_input_collapsed_motion"||p.at("target")!="original_fault_prior_times_exact_all_observation_Gaussian_likelihood")throw std::runtime_error("unsupported fixture contract");
        if(p.at("generator_version")!=1||!p.at("tree_revision").is_string()||p.at("tree_revision").get<std::string>().empty()||!p.at("stimulus_fnv1a64").is_string())throw std::runtime_error("missing provenance");
        out.faults.declared=true;out.faults.probability=p.at("fault_probability").get<double>();out.faults.covariance=p.at("fault_covariance").get<Noise>();
        if(!std::isfinite(out.faults.probability)||out.faults.probability<0||out.faults.probability>1||!positiveNoise(out.faults.covariance))throw std::runtime_error("invalid original fault law");
        for(const auto& value:p.at("problems")){CollapsedMotionPoint point;std::string reason;if(!decodeFaultPoint(value.at("point"),point,reason))throw std::runtime_error(reason);
            const auto input=value.at("raw_input").get<std::vector<double>>();for(double x:input)if(!std::isfinite(x))throw std::runtime_error("nonfinite input");
            if(value.at("node")!=2||input.size()!=130||point.packets.size()!=64)throw std::runtime_error("fixed 64-frame input contract");
            out.locations.push_back(value.at("input_location").get<std::string>());out.points.push_back(std::move(point));}
        if(out.points.empty())throw std::runtime_error("no frozen problems");
        out.valid=true;out.reason="strict_checksum_dimensions_finite_ids_and_Gaussian_Gram_validated";
    }catch(const std::exception& e){out.reason=e.what();}return out;
}
}

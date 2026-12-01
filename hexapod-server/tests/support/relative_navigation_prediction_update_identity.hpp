#pragma once
#include <cmath>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE accuracy-repair algebra: candidate−original =
// (candidate−local) + (local−original). Gates and Stage-2 scoring live
// elsewhere; this only proves the declared prediction/update identity on
// frozen branch-stage artifacts. Not production, not Stage 3/4.
inline constexpr const char* kBranchStageReportSha256=
    "c5f1387037f7204673008d8e0a86f78b82321090f4aef13b90630ef25bdc7fbf";
inline constexpr const char* kMixtureMomentReportSha256=
    "111f416f2d909516208631b4e0382add69af61701aa8667684c2325a8c573616";
inline constexpr const char* kShapeCandidateReportSha256=
    "ace7feae7934fda3769e86463f29ecd45007f7e2105a8472b8ee764ba8a3d59f";

inline bool sha256FileMatches(const std::string& path,const std::string& expected_hex){
    static const uint32_t K[64]={
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    auto rotr=[](uint32_t x,uint32_t n){return (x>>n)|(x<<(32-n));};
    std::ifstream in(path,std::ios::binary);if(!in)return false;
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(in)),std::istreambuf_iterator<char>());
    uint64_t bitlen=uint64_t(data.size())*8;
    data.push_back(0x80);while((data.size()%64)!=56)data.push_back(0);
    for(int i=7;i>=0;--i)data.push_back(uint8_t((bitlen>>(8*i))&0xff));
    uint32_t h[8]={0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    for(size_t off=0;off<data.size();off+=64){
        uint32_t w[64];for(int i=0;i<16;++i)w[i]=(uint32_t(data[off+4*i])<<24)|(uint32_t(data[off+4*i+1])<<16)|
            (uint32_t(data[off+4*i+2])<<8)|uint32_t(data[off+4*i+3]);
        for(int i=16;i<64;++i){const uint32_t s0=rotr(w[i-15],7)^rotr(w[i-15],18)^(w[i-15]>>3);
            const uint32_t s1=rotr(w[i-2],17)^rotr(w[i-2],19)^(w[i-2]>>10);w[i]=w[i-16]+s0+w[i-7]+s1;}
        uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
        for(int i=0;i<64;++i){const uint32_t S1=rotr(e,6)^rotr(e,11)^rotr(e,25);const uint32_t ch=(e&f)^((~e)&g);
            const uint32_t t1=hh+S1+ch+K[i]+w[i];const uint32_t S0=rotr(a,2)^rotr(a,13)^rotr(a,22);
            const uint32_t maj=(a&b)^(a&c)^(b&c);const uint32_t t2=S0+maj;
            hh=g;g=f;f=e;e=d+t1;d=c;c=b;b=a;a=t1+t2;}
        h[0]+=a;h[1]+=b;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=hh;}
    static const char* hexd="0123456789abcdef";std::string got;got.resize(64);
    for(int i=0;i<8;++i)for(int b=0;b<4;++b){const uint8_t v=uint8_t((h[i]>>(24-8*b))&0xff);
        got[i*8+2*b]=hexd[v>>4];got[i*8+2*b+1]=hexd[v&0xf];}
    return got==expected_hex;
}

struct PredictionUpdateIdentityRow {
    std::string history_id;
    unsigned frame{};
    double after_mean_difference_m{};
    double local_update_mean_difference_m{};
    double upstream_and_prior_shape_contribution_m{};
    double decomposition_closure_error_m{};
    bool identity_holds{};
};
struct PredictionUpdateIdentityResult {
    bool valid{};
    std::string reason{"not_run"};
    std::string report_sha256;
    std::vector<PredictionUpdateIdentityRow> rows;
    size_t identities_checked{};
    size_t identity_failures{};
};

// Prove candidate−original = local_update + upstream on every frozen stage row
// that publishes the three terms (node2/mask0 conditional branch screen).
inline PredictionUpdateIdentityResult verifyPredictionUpdateIdentity(const std::string& branch_stage_report_path,
        double closure_tol=1e-15){
    PredictionUpdateIdentityResult out;out.report_sha256=kBranchStageReportSha256;
    if(!sha256FileMatches(branch_stage_report_path,kBranchStageReportSha256)){
        out.reason="branch_stage_report_digest_mismatch_or_unreadable";return out;}
    std::ifstream in(branch_stage_report_path);if(!in){out.reason="branch_stage_report_unreadable";return out;}
    nlohmann::json report;in>>report;
    if(!report.contains("histories")){out.reason="branch_stage_missing_histories";return out;}
    for(const auto& history:report["histories"]){
        const std::string id=history.at("id").get<std::string>();
        for(const auto& stage:history.at("stages")){
            PredictionUpdateIdentityRow row;row.history_id=id;row.frame=stage.at("frame").get<unsigned>();
            row.after_mean_difference_m=stage.at("after_mean_difference_m").get<double>();
            row.local_update_mean_difference_m=stage.at("local_update_mean_difference_m").get<double>();
            row.upstream_and_prior_shape_contribution_m=stage.at("upstream_and_prior_shape_contribution_m").get<double>();
            row.decomposition_closure_error_m=stage.at("decomposition_closure_error_m").get<double>();
            const double reconstructed=row.local_update_mean_difference_m+row.upstream_and_prior_shape_contribution_m;
            const double closure=std::abs(row.after_mean_difference_m-reconstructed);
            row.identity_holds=std::isfinite(closure)&&closure<=closure_tol&&
                std::abs(row.decomposition_closure_error_m)<=closure_tol;
            if(!row.identity_holds)++out.identity_failures;
            ++out.identities_checked;out.rows.push_back(std::move(row));
        }
    }
    out.valid=out.identities_checked>=16&&out.identity_failures==0; // 4 histories × 4 frames
    out.reason=out.valid?"prediction_update_mean_identity_holds_on_frozen_branch_stages":
        "prediction_update_mean_identity_failed";
    return out;
}

struct OriginalInnovationStage2Score {
    std::string id; // h0-drift-f4 style
    double mean_reference_sd{}; // original mixture vs frozen reference
    double cdf_difference{}; // sobol2048 nonlinear CDF probe vs reference
    double evidence_abs_nat{}; // |log_evidence − oracle|
    bool mean_pass{};
    bool cdf_pass{};
    bool evidence_pass{};
    bool cdf_probes_valid{};
};
struct OriginalInnovationStage2Result {
    bool harness_valid{};
    bool stage2_passed{};
    std::string reason{"not_run"};
    std::string mixture_sha256;
    std::string shape_sha256;
    std::vector<OriginalInnovationStage2Score> histories;
    size_t mean_failures{};
    size_t cdf_failures{};
    size_t evidence_failures{};
};

// Wire the campaign's original-innovation / shape-preserving repair into the
// Stage-2 probe: mixture-moment means + sobol2048 CDF/evidence vs the SAME
// frozen filtered-prefix references, under UNCHANGED predeclared gates.
inline OriginalInnovationStage2Result scoreOriginalInnovationStage2(
        const std::string& mixture_report_path,const std::string& shape_report_path,
        double mean_gate=0.25,double cdf_gate=0.05,double evidence_gate=0.1){
    OriginalInnovationStage2Result out;
    out.mixture_sha256=kMixtureMomentReportSha256;out.shape_sha256=kShapeCandidateReportSha256;
    if(!sha256FileMatches(mixture_report_path,kMixtureMomentReportSha256)){
        out.reason="mixture_moment_report_digest_mismatch";return out;}
    if(!sha256FileMatches(shape_report_path,kShapeCandidateReportSha256)){
        out.reason="shape_candidate_report_digest_mismatch";return out;}
    std::ifstream min(mixture_report_path),sin(shape_report_path);
    if(!min||!sin){out.reason="original_innovation_reports_unreadable";return out;}
    nlohmann::json mixture,shape;min>>mixture;sin>>shape;
    std::map<std::string,double> mean_by_stem;
    for(const auto& h:mixture.at("histories")){
        const std::string id=h.at("id").get<std::string>();
        mean_by_stem[id]=std::abs(h.at("original_vs_reference_mean_over_reference_SD").at("maximum").get<double>());
    }
    const std::array<std::pair<const char*,const char*>,4> map{{
        {"h0-drift-f4","h0-drift"},{"h1-drift-f4","h1-drift"},
        {"h2-missing-f4","h2-missing"},{"h3-missing-f4","h3-missing"}}};
    std::map<std::string,nlohmann::json> sobol;
    for(const auto& r:shape.at("requests")){
        if(r.value("frame",0)==4&&r.value("rule","")=="sobol2048"&&r.value("status","")=="completed")
            sobol[r.at("id").get<std::string>()]=r;
    }
    for(const auto& [f4_id,stem]:map){
        OriginalInnovationStage2Score score;score.id=f4_id;
        if(!mean_by_stem.count(stem)||!sobol.count(std::string(f4_id)+"-sobol2048")){
            out.reason=std::string("missing_original_innovation_artifact_")+f4_id;return out;}
        const auto& slot=sobol[std::string(f4_id)+"-sobol2048"];
        score.mean_reference_sd=mean_by_stem[stem];
        score.cdf_difference=std::abs(slot.at("maximum_CDF_difference").get<double>());
        score.evidence_abs_nat=std::abs(slot.at("log_evidence_difference_from_oracle").get<double>());
        score.cdf_probes_valid=slot.at("CDF_probes_valid").get<bool>();
        score.mean_pass=score.mean_reference_sd<=mean_gate;
        score.cdf_pass=score.cdf_probes_valid&&score.cdf_difference<=cdf_gate;
        score.evidence_pass=score.evidence_abs_nat<=evidence_gate;
        if(!score.mean_pass)++out.mean_failures;
        if(!score.cdf_pass)++out.cdf_failures;
        if(!score.evidence_pass)++out.evidence_failures;
        out.histories.push_back(std::move(score));
    }
    out.harness_valid=out.histories.size()==4;
    out.stage2_passed=out.harness_valid&&out.mean_failures==0&&out.cdf_failures==0&&out.evidence_failures==0;
    out.reason=out.stage2_passed?"original_innovation_stage2_gates_passed":
        "original_innovation_stage2_gates_failed_without_retuning";
    return out;
}
}

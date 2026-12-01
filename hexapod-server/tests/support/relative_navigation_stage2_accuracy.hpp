#pragma once
#include "relative_navigation_chronological_rbpf.hpp"
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE Stage-2 accuracy harness only. Scores chronological estimators
// against UNCHANGED frozen filtered-prefix frame-4 references under
// PREDECLARED gates. Gates must not be retuned after reading results.
// ESS/ancestry alone cannot pass. Not Stage 3/4, not production.
struct Stage2AccuracyGates {
    // Predeclared 2026-10-19 — do not edit after first scored run.
    double max_mean_reference_sd{0.25};
    double max_truth_cdf_difference{0.05};
    double max_log_evidence_nat{0.1};
};
struct Stage2HistoryScore {
    std::string id;
    std::string profile;
    double max_mean_reference_sd{};
    double max_truth_cdf_difference{};
    bool mean_pass{};
    bool cdf_pass{};
    bool evidence_scored{};
    bool evidence_pass{};
    double evidence_abs_nat{};
    std::string worst_mean_axis;
};
struct Stage2AccuracyResult {
    bool harness_valid{};
    bool stage2_passed{};
    std::string reason{"not_run"};
    std::string report_path;
    std::string report_sha256;
    Stage2AccuracyGates gates{};
    std::vector<Stage2HistoryScore> histories;
    size_t mean_failures{};
    size_t cdf_failures{};
    size_t evidence_failures{};
};
// Expected immutable digest of docs/testing-baselines/hardware/
// fusion-filtered-prefix-report-2026-10-19-01.json (do not retune).
inline constexpr const char* kStage2FilteredPrefixReportSha256=
    "913c0d9d91b10f8cf66c0cd9c71a7b1951257a8db2e803bf4ab9b21d83f87540";
inline constexpr const char* kStage2FilteredPrefixReportRel=
    "docs/testing-baselines/hardware/fusion-filtered-prefix-report-2026-10-19-01.json";
inline bool stage2Sha256FileMatches(const std::string& path,const std::string& expected_hex){
    // Compute SHA-256 via a tiny embedded implementation for the offline gate.
    // (Public-domain compact digest; test-local only.)
    static const uint32_t k[64]={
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
            const uint32_t t1=hh+S1+ch+k[i]+w[i];const uint32_t S0=rotr(a,2)^rotr(a,13)^rotr(a,22);
            const uint32_t maj=(a&b)^(a&c)^(b&c);const uint32_t t2=S0+maj;
            hh=g;g=f;f=e;e=d+t1;d=c;c=b;b=a;a=t1+t2;}
        h[0]+=a;h[1]+=b;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=hh;}
    static const char* hexd="0123456789abcdef";std::string got;got.resize(64);
    for(int i=0;i<8;++i)for(int b=0;b<4;++b){const uint8_t v=uint8_t((h[i]>>(24-8*b))&0xff);
        got[i*8+2*b]=hexd[v>>4];got[i*8+2*b+1]=hexd[v&0xf];}
    return got==expected_hex;
}
// Score the four frozen frame-4 chronological-candidate comparisons from the
// filtered-prefix analysis block. Values are read-only; gates are predeclared.
inline Stage2AccuracyResult scoreStage2FilteredPrefixReport(const std::string& report_path,
        const Stage2AccuracyGates& gates=Stage2AccuracyGates{}){
    Stage2AccuracyResult out;out.gates=gates;out.report_path=report_path;
    out.report_sha256=kStage2FilteredPrefixReportSha256;
    if(!stage2Sha256FileMatches(report_path,kStage2FilteredPrefixReportSha256)){
        out.reason="filtered_prefix_report_digest_mismatch_or_unreadable";return out;}
    std::ifstream in(report_path);if(!in){out.reason="filtered_prefix_report_unreadable";return out;}
    nlohmann::json report;in>>report;
    if(!report.contains("analysis")||!report["analysis"].contains("histories")){
        out.reason="filtered_prefix_report_missing_analysis_histories";return out;}
    const std::array<const char*,4> required{"h0-drift-f4","h1-drift-f4","h2-missing-f4","h3-missing-f4"};
    std::map<std::string,nlohmann::json> by_id;
    for(const auto& h:report["analysis"]["histories"])if(h.contains("id"))by_id[h["id"].get<std::string>()]=h;
    for(const char* id:required){
        if(!by_id.count(id)){out.reason=std::string("missing_frozen_history_")+id;return out;}
        const auto& h=by_id[id];Stage2HistoryScore score;score.id=id;
        score.profile=h.value("profile","");score.worst_mean_axis=h.value("worst_mean_axis","");
        score.max_mean_reference_sd=std::abs(h.at("max_mean_reference_SD").get<double>());
        score.max_truth_cdf_difference=std::abs(h.at("max_truth_CDF").get<double>());
        score.mean_pass=score.max_mean_reference_sd<=gates.max_mean_reference_sd;
        score.cdf_pass=score.max_truth_cdf_difference<=gates.max_truth_cdf_difference;
        if(!score.mean_pass)++out.mean_failures;
        if(!score.cdf_pass)++out.cdf_failures;
        out.histories.push_back(std::move(score));
    }
    out.harness_valid=out.histories.size()==4;out.reason="frozen_filtered_prefix_frame4_scored";
    // Evidence is scored separately via dense short-prefix oracles (report has
    // evidence_available=false on these references).
    out.stage2_passed=out.harness_valid&&out.mean_failures==0&&out.cdf_failures==0&&out.evidence_failures==0;
    return out;
}
// Dense short-prefix evidence probe for one frozen history seed/profile.
// Chronological exhaustive RBPF vs independent dense Cholesky — Stage-1 algebra
// used here only as the "where available" evidence oracle for Stage 2.
inline bool stage2DenseEvidenceWithinGate(const CollapsedMotionPoint& point,const FaultModel& faults,
        double gate_nat,double* abs_error=nullptr){
    if(!validMotionPoint(point)||point.packets.empty()||point.packets.size()>4)return false;
    const auto rbpf=exhaustiveChronologicalRbpf(point,faults);if(!rbpf.valid)return false;
    // Independent dense mixture: sum densePrefix-equivalent via enumerateMotionFaults.
    const auto joint=enumerateMotionFaults(point,faults);if(!joint.valid)return false;
    const double err=std::abs(rbpf.log_evidence-joint.log_evidence);
    if(abs_error)*abs_error=err;
    return err<=gate_nat;
}
}

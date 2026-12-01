#pragma once
#include "relative_navigation_sensor_model.hpp"
#include "relative_navigation_product_moments.hpp"
#include <vector>
namespace test_local::relative_navigation {
// TEST ONLY. Bounded cloned trajectory for RAW exposure factors. Not linked to
// runtime, not interchangeable with receipt-time physical packets.
inline constexpr size_t kFlowErrorSize=4,kExposureParameterSize=kCalibrationSize+kFlowErrorSize;
// Nominal-minus-true: additive raw image-rate bias xy [rad/s], relative gain xy.
// z_i = (1-error_gain_i)*ideal_i - error_bias_i + white_camera_noise_i.
using FlowErrorVector=std::array<double,kFlowErrorSize>;
using FlowErrorCovariance=std::array<FlowErrorVector,kFlowErrorSize>;
using ExposureParameterVector=std::array<double,kExposureParameterSize>;
using ExposureParameterCovariance=std::array<ExposureParameterVector,kExposureParameterSize>;
struct ExposureSettings {
    Settings prior{};
    double gyro_error_std{.015},gyro_correlation_s{.04};
    bool gyro_error_model_qualified{false}; // Synthetic declarations, never vendor defaults.
    uint64_t history_us{150000};size_t maximum_knots{40};
    // Statistical oracle ONLY: declared generated inliers, no fault contamination.
    // Gaussian primitive errors need not produce Gaussian nonlinear readings;
    // this uncensored path also isolates that approximation's negative controls.
    // Default fault guard remains 9.21. No runtime flag exposes this test switch.
    bool gaussian_consistency_oracle{false};
    // Persistent consider parameters, NOT independently redrawn camera R.
    // All-zero defaults retain the old model/negative control. Nonzero priors
    // require an explicit synthetic model declaration and calibration revision.
    // Gain sensitivity is first-order, not a general nonlinear calibration
    // model; this declaration does NOT qualify its uncertainty or physical use.
    FlowErrorCovariance flow_error_covariance{};
    std::array<FlowErrorVector,kCalibrationSize> geometry_flow_cross{};
    bool flow_error_model_qualified{false};
    // Test-only exact product path: known geometry/yaw/gyro, independent
    // initial motion/parameters, at most 12 clones. Never auto-enabled.
    bool exact_known_geometry_products{false};
};
struct ExposureKnot {
    uint64_t stream{},sequence{},acquisition_us{},calibration_revision{};
    double roll{},pitch{},height_m{.17},vertical_velocity_mps{};
    Vec3 body_gyro{}; // Qualified mean body rate over the preceding knot interval.
    hexapod_bridge::flow::Mount mount{};
    bool acquisition_qualified{false};
    Vec3 known_world_acceleration{}; // Synthetic known input, exact-product path only.
};
struct FlowExposure {
    uint64_t stream{},sequence{},start_us{},end_us{},arrival_us{},calibration_revision{};
    std::array<double,2> mean_rate{};
    Noise camera_noise{{{.000009,0},{0,.000009}}};
    bool interval_qualified{false};
    // Overlapping integrations may reuse gyro states, NOT unknown/shared image noise.
    bool independent_camera_noise{false};
};
using ExposureMotion=std::array<double,9>;
using ExposureMotionCovariance=std::array<ExposureMotion,9>;
using ExposureCalibrationCross=std::array<CalibrationVector,9>;
// Test-local declaration, NOT an authentication/physical-qualification mechanism.
// Reusing the rejected flow history is explicitly not independent initialization.
enum class EpochPriorSource { Unknown, ReusedFlowHistory, IndependentSyntheticOracle };
struct EpochPrior {
    EpochPriorSource source{EpochPriorSource::Unknown};
    uint64_t evidence_id{},acquisition_us{},gyro_stream{},gyro_sequence{},calibration_revision{};
    // A NEW relative origin/frame: px=py=yaw=0 exactly. Other means and all
    // motion/calibration cross covariances must describe the independent prior.
    ExposureMotion mean{};
    ExposureMotionCovariance covariance{};
    ExposureCalibrationCross calibration_cross{};
    std::array<FlowErrorVector,9> flow_error_cross{};
};
struct ExposureParameters {
    ExposureParameterVector mean{}; // Always zero: the filter does not calibrate.
    ExposureParameterCovariance covariance{};
    std::array<ExposureParameterVector,6> motion_cross{};
    uint64_t calibration_revision{};
};
struct ExposureHealth {
    std::string reason{"epoch_required"};
    bool model_valid{false},confidence_usable{false},gyro_fresh{false},flow_fresh{false};
    bool eligible{false},coasting{false};
    // Eligibility is model-conditional diagnostic availability, not a proof
    // against unmodelled bias/contamination and NEVER control qualification.
    bool uncertainty_qualified{false};
    uint64_t gyro_age_us{},flow_age_us{},last_flow_acquisition_us{};
};
struct ExposureDiagnostics {
    std::string reason{"not_initialized"};double nis{};
    uint64_t accepted{},innovation_rejected{};size_t knots{},covariance_dimension{};
    // Under the declared test model, NOT physical qualification. Innovation
    // rejection quarantines eligibility until explicit relative-epoch restart.
    bool confidence_usable{true};
    std::string quarantine_reason;
    // Only the uncensored exact-product reference has a deterministic accepted
    // factor set. Guarded/data-dependent selection remains a separate model.
    bool chronological_replay{false};
    uint64_t replay_passes{},replayed_factors{},folded_factors{};
    size_t pending_factors{},anchor_knots{},peak_replay_knots{};
};
struct ExposureBounds {
    bool computed{false},confidence_qualified{false};
    std::string reason{"exact_product_model_required"};
    uint64_t epoch{},calibration_revision{},gyro_stream{},gyro_sequence{},flow_stream{},flow_sequence{};
    uint64_t acquisition_us{},last_flow_acquisition_us{},evaluated_host_us{},accepted_exposures{};
    double joint_risk{};unsigned family_coordinates{};
    std::array<product_bounds::Interval,4> intervals{};
};
struct ExposureMomentAudit {
    size_t stride{},dimension{};std::vector<double> covariance;
    std::array<product_bounds::Marginal,4> marginals{};
};
class ExposureFilter {
public:
    explicit ExposureFilter(ExposureSettings settings={}):settings_(settings){}
    // First epoch only. A second call cannot clear quarantine or join blind time.
    bool start(const ExposureKnot&);
    bool reacquire(const ExposureKnot&,const EpochPrior&,uint64_t host_now_us);
    bool predict(const ExposureKnot&);
    // Receipt clock is separate from newest gyro acquisition. Omitted only in
    // fixtures whose host clock equals their latest acquisition.
    bool update(const FlowExposure&,uint64_t host_now_us=0);
    State state(uint64_t host_now_us=0)const;
    // Eligibility at a caller-supplied current host time. Predictions/duplicate
    // receipts cannot renew flow evidence. Omit host time only for fixtures
    // whose current host time equals their latest knot acquisition.
    ExposureHealth health(uint64_t host_now_us)const;
    std::array<double,3> gyroError()const;
    ExposureParameters parameters()const;
    const ExposureDiagnostics& diagnostics()const{return diagnostics_;}
    bool fullCovarianceValid()const;
    // Diagnostic unconditional bounds only. A timestamp/source-bound result is
    // NOT a posterior, guarded-population qualification, or motion authority.
    ExposureBounds bounds(uint64_t host_now_us,double joint_risk=.05,unsigned family_coordinates=4)const;
    // Cheap diagnostic cache check, NEVER a confidence/motion-authority check.
    bool boundSnapshotMatches(const ExposureBounds&,uint64_t host_now_us)const;
    ExposureMomentAudit momentAudit()const;
    // Forward exposure predictor for generated fixtures and independent oracles.
    // Inputs at each knot: px,py,vx,vy,yaw,residual yaw bias,gyro error xyz.
    using Motion=ExposureMotion;
    static bool imageSlice(const ExposureKnot&,const ExposureKnot&,
        const Motion&,const Motion&,const CalibrationVector&,std::array<double,2>&);
private:
    struct Clone {ExposureKnot input;std::array<double,17> x{};};
    struct Square {
        size_t n{};std::vector<double> values;
        explicit Square(size_t dimension=0):n(dimension),values(n*n){}
        double* operator[](size_t i){return values.data()+i*n;}
        const double* operator[](size_t i)const{return values.data()+i*n;}
    };
    struct ReplayState {
        std::vector<Clone> clones;Square covariance;
        product_bounds::ProductMoments moments;
    };
    bool chronologicalReplay()const{return settings_.exact_known_geometry_products&&settings_.gaussian_consistency_oracle;}
    ReplayState replayState()const;
    void restoreReplayState(const ReplayState&);
    bool replayAccepted(const FlowExposure*,const ExposureKnot*);
    bool applyExposure(const FlowExposure&);
    bool validSettings()const;
    size_t stride()const{return settings_.exact_known_geometry_products?17:9;}
    bool initializeProducts(const EpochPrior&);
    bool productJacobian(size_t,size_t,std::vector<std::array<double,2>>&)const;
    ExposureParameterCovariance parameterPrior()const;
    bool initialize(const ExposureKnot&,const EpochPrior&);
    bool validKnot(const ExposureKnot&)const;
    bool safe(const std::vector<Clone>&)const;
    bool meanImage(const std::vector<Clone>&,size_t,size_t,const ExposureParameterVector&,std::array<double,2>&)const;
    void marginalizeOldest();
    ExposureSettings settings_;std::vector<Clone> clones_;Square covariance_;
    product_bounds::ProductMoments product_moments_;
    std::array<std::array<double,2>,2> gain_loading_{};
    std::vector<FlowExposure> consumed_;
    // A single pre-factor anchor, never a corrected-state replay base. Prefix
    // factors are folded exactly once; overlapping endpoints stay in the anchor
    // until no pending factor needs them. No whole-epoch trajectory is retained.
    ReplayState replay_anchor_;
    std::vector<FlowExposure> replay_factors_;
    bool replay_worker_{false};
    uint64_t flow_stream_{},retired_sequence_{},epoch_{};
    uint64_t last_flow_acquisition_us_{},last_flow_sequence_{},last_prior_evidence_id_{};
    bool valid_{false};ExposureDiagnostics diagnostics_;
};
}

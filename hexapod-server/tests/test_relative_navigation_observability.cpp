#include "support/relative_navigation_observability.hpp"
#include <fstream>
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};
void check(bool pass,const char* what){++checks;if(!pass)throw std::runtime_error(what);}
#ifndef E1_UTILITY_REPORT
#define E1_UTILITY_REPORT "/tmp/fusion-observability-utility-report-2026-10-19-01.json"
#endif
void spectrumContracts(){
    cl::TrajectorySquare identity(3);identity[0][0]=identity[1][1]=identity[2][2]=1;
    cl::EigenSpectrum s;
    check(cl::jacobiSymmetric(identity,s,cl::ObservabilityContract::rank_relative_tol),"identity spectrum");
    check(s.valid&&s.numerical_rank==3,"identity full rank");
    cl::TrajectorySquare zero(2);
    check(cl::jacobiSymmetric(zero,s,cl::ObservabilityContract::rank_relative_tol)&&s.numerical_rank==0,"zero has rank 0");
    cl::TrajectorySquare rank1(2);rank1[0][0]=4;rank1[0][1]=rank1[1][0]=2;rank1[1][1]=1;
    check(cl::jacobiSymmetric(rank1,s,cl::ObservabilityContract::rank_relative_tol)&&s.numerical_rank==1,"rank-1 fixture");
    auto meas=cl::measurementInformation(identity);
    check(cl::jacobiSymmetric(meas,s,cl::ObservabilityContract::rank_relative_tol)&&s.numerical_rank==0,
        "prior identity alone is not measurement information");
}
void motionAuditsE0(){
    json regimes=json::array();
    size_t with_measurements=0,without=0;
    for(cl::MotionRegime regime:{cl::MotionRegime::Stationary,cl::MotionRegime::Straight,cl::MotionRegime::Lateral,
            cl::MotionRegime::Turning,cl::MotionRegime::HeightChange}){
        const auto fixture=cl::synthesizeMotion(regime,4,991401+unsigned(regime));
        cl::LatentTrajectory model(cl::matchedCandidateSettings(false),sc::prior()[1],sc::prior()[1].conditional_prior.front(),fixture.true_knots.front());
        check(cl::buildMotionModel(fixture,0,model),"motion model complete");
        const auto graph=cl::sparseTrajectoryBatch(model);
        check(graph.valid,"motion sparse graph");
        const auto flow=cl::auditSparseObservability(graph,cl::motionName(regime),"flow_active",false);
        check(flow.valid&&!flow.confidence_qualified&&!flow.control_qualified,"flow audit is diagnostic only");
        check(flow.active_factors>0,"flow ablation retains active factors");
        check(flow.measurement_only.numerical_rank>0,"active flow contributes measurement rank");
        check(flow.prior_whitened.numerical_rank>=flow.measurement_only.numerical_rank,"prior-whitened rank is not below measurement rank");
        const auto none=cl::auditSparseObservability(graph,cl::motionName(regime),"no_measurement_factors",true);
        check(none.valid&&none.active_factors==0&&none.measurement_only.numerical_rank==0,
            "command-only kinematics without measurements have zero measurement rank");
        check(none.prior_dominated_fraction==1,"empty measurement leaves every direction prior-dominated");
        ++with_measurements;++without;
        regimes.push_back({{"motion",flow.motion},{"ablation",flow.ablation},{"dimension",flow.dimension},
            {"active_factors",flow.active_factors},{"measurement_rank",flow.measurement_only.numerical_rank},
            {"prior_whitened_rank",flow.prior_whitened.numerical_rank},
            {"prior_dominated_fraction",flow.prior_dominated_fraction},
            {"velocity_height_coupling_abs",flow.velocity_height_coupling_abs},
            {"command_only_measurement_rank",none.measurement_only.numerical_rank}});
    }
    check(with_measurements==5&&without==5,"all five declared motion regimes audited");
    const auto drift=sc::generate(4,991402,sc::Profile::StochasticDrift);
    auto settings=cl::matchedCandidateSettings(false);settings.faults.probability=0;
    const auto& node=sc::prior().front().conditional_prior.front();
    cl::LatentTrajectory drift_model(settings,sc::prior().front(),node,sc::nominal(0));
    for(unsigned end=2;end<=drift.records.size();end+=2){
        check(drift_model.declare(sc::plan(end)),"drift plan");
        for(unsigned i=end-1;i<=end;++i)check(drift_model.predict(sc::nominal(i)),"drift predict");
        for(unsigned i=end-1;i<=end;++i)check(drift_model.update(drift.records[i-1],sc::time(end)),"drift packet");
    }
    check(drift_model.complete(),"drift complete");
    const auto drift_graph=cl::sparseTrajectoryBatch(drift_model);
    const auto drift_audit=cl::auditSparseObservability(drift_graph,"stochastic_drift_development","flow_active",false);
    check(drift_audit.valid&&drift_audit.measurement_only.numerical_rank>0,"development drift has measurement rank");
    std::cout<<json{{"case","observability_e0_contracts"},{"checks",checks},{"passed",true},
        {"estimator",cl::ObservabilityContract::name},{"regimes",regimes},
        {"stochastic_drift_measurement_rank",drift_audit.measurement_only.numerical_rank},
        {"stochastic_drift_prior_dominated_fraction",drift_audit.prior_dominated_fraction},
        {"development_screen_passed",false},{"deadline_wall_clock_achieved",false},
        {"confidence_qualified",false},{"control_qualified",false}}.dump()<<'\n';
}
json outputFieldsJson(const cl::OutputScopedReport& r){
    json arr=json::array();
    for(const auto& o:r.outputs)arr.push_back({{"name",o.name},{"prior_dominated",o.prior_dominated},
        {"measurement_constrains",o.measurement_constrains},{"prior_variance",o.prior_variance},
        {"posterior_variance",o.posterior_variance},{"measurement_information",o.measurement_information},
        {"valid_field_defined",o.valid_field_defined},{"freshness_field_defined",o.freshness_field_defined},
        {"provenance_field_defined",o.provenance_field_defined},{"uncertainty_scoped",o.uncertainty_scoped},
        {"certifies_yaw",o.certifies_yaw},{"certifies_global_position",o.certifies_global_position},
        {"provenance",o.provenance}});
    return arr;
}
void e1UtilityReport(){
    // Freeze contract names/tolerances before scoring (already in OutputScopedContract).
    check(std::string(cl::OutputScopedContract::name)=="output_scoped_observability_v1","frozen E1 name");
    check(cl::OutputScopedContract::prior_dominated_ratio==0.95,"frozen prior-dominated ratio");
    check(cl::OutputScopedContract::diagnostic_range_sd_m==0.01,"frozen diagnostic range sd");
    json cells=json::array();
    double worst_cross=0,worst_cross_over_vh=0;
    size_t flow_prior_dom_vh=0,flow_constrained_vh=0,range_constrained_height=0,attitude_constrained_gyro=0;
    size_t command_only_rank_sum=0;
    for(cl::MotionRegime regime:{cl::MotionRegime::Stationary,cl::MotionRegime::Straight,cl::MotionRegime::Lateral,
            cl::MotionRegime::Turning,cl::MotionRegime::HeightChange}){
        const auto fixture=cl::synthesizeMotion(regime,4,991501+unsigned(regime));
        check(cl::estimatorInputsExcludeTruth(fixture),"truth state is not an estimator input");
        cl::LatentTrajectory model(cl::matchedCandidateSettings(false),sc::prior()[1],sc::prior()[1].conditional_prior.front(),fixture.true_knots.front());
        check(cl::buildMotionModel(fixture,0,model),"E1 motion model");
        const auto graph=cl::sparseTrajectoryBatch(model);
        check(graph.valid,"E1 sparse graph");
        json ablations=json::array();
        for(cl::SensorAblation ablation:{cl::SensorAblation::FlowOnly,cl::SensorAblation::IndependentRangeDiagnostic,
                cl::SensorAblation::AttitudeGyroDiagnostic,cl::SensorAblation::ContactsCommandOnly}){
            const auto report=cl::auditOutputScoped(model,graph,cl::motionName(regime),ablation);
            check(report.valid,"E1 output-scoped report valid");
            check(!report.confidence_qualified&&!report.control_qualified,"E1 carries no authority");
            check(!report.height_certifies_yaw,"height does not certify yaw");
            check(!report.stationary_pseudo_measurement_added,"no stationary pseudo-measurement");
            check(!report.truth_leak_into_estimator_inputs,"no truth leak flag");
            check(report.outputs.size()==cl::OutputScopedContract::n_physical+2,"physical outputs plus gain atoms");
            for(const auto& o:report.outputs){
                check(o.valid_field_defined&&o.freshness_field_defined&&o.provenance_field_defined,"publication fields defined");
                check(o.uncertainty_scoped&&!o.certifies_yaw&&!o.certifies_global_position,"scoped uncertainty only");
            }
            if(ablation==cl::SensorAblation::ContactsCommandOnly){
                check(report.measurement_rank==0,"contacts/command-only has zero measurement rank");
                check(report.active_factors==0,"contacts/command-only drops flow factors");
                command_only_rank_sum+=report.measurement_rank;
            }
            if(ablation==cl::SensorAblation::FlowOnly){
                check(report.active_factors>0&&report.measurement_rank>0,"flow_only retains measurement rank");
                for(const auto& o:report.outputs){
                    if(o.name=="vx"||o.name=="vy"||o.name=="height_error"){
                        flow_prior_dom_vh+=o.prior_dominated;flow_constrained_vh+=o.measurement_constrains;}
                    if(o.name=="gain_x"||o.name=="gain_y")check(o.prior_dominated,"gains stay mixture atoms / prior-dominated");
                }
                worst_cross=std::max(worst_cross,report.coupling.cross_group_abs);
                worst_cross_over_vh=std::max(worst_cross_over_vh,report.coupling.cross_over_vh_internal);
            }
            if(ablation==cl::SensorAblation::IndependentRangeDiagnostic){
                check(report.measurement_rank>=1,"independent-range diagnostic adds measurement rank");
                for(const auto& o:report.outputs)if(o.name=="height_error"&&o.measurement_constrains)++range_constrained_height;
            }
            if(ablation==cl::SensorAblation::AttitudeGyroDiagnostic){
                for(const auto& o:report.outputs)
                    if((o.name=="gyro_error_x"||o.name=="gyro_error_y"||o.name=="gyro_error_z"||
                        o.name=="roll_error"||o.name=="pitch_error")&&o.measurement_constrains)++attitude_constrained_gyro;
            }
            ablations.push_back({{"ablation",report.ablation},{"active_factors",report.active_factors},
                {"measurement_rank",report.measurement_rank},
                {"cross_group_abs",report.coupling.cross_group_abs},
                {"velocity_height_internal_abs",report.coupling.velocity_height_internal_abs},
                {"scale_bias_heading_internal_abs",report.coupling.scale_bias_heading_internal_abs},
                {"cross_over_vh_internal",report.coupling.cross_over_vh_internal},
                {"weak_eigenvalue",report.weakest.measurement_eigenvalue},
                {"weak_dominant_physical",report.weakest.dominant_physical},
                {"outputs",outputFieldsJson(report)}});
        }
        cells.push_back({{"motion",cl::motionName(regime)},{"ablations",ablations}});
    }
    check(command_only_rank_sum==0,"all command-only cells stay rank 0");
    check(range_constrained_height>=1,"independent-range diagnostic constrains height in at least one regime");
    check(attitude_constrained_gyro>=1,"attitude/gyro diagnostic constrains attitude/gyro in at least one regime");
    // Flow-only on short f4 histories is expected to leave much of velocity/height prior-dominated.
    check(flow_prior_dom_vh+flow_constrained_vh==15,"three VH outputs across five regimes");
    const auto stationary=cl::synthesizeMotion(cl::MotionRegime::Stationary,4,7);
    check(cl::estimatorInputsExcludeTruth(stationary),"stationary truth exclusion");
    json report{
        {"report",cl::OutputScopedContract::report_name},
        {"estimator",cl::OutputScopedContract::name},
        {"date","2026-10-19"},
        {"scope","offline_observability_utility_diagnostic"},
        {"frozen_before_scoring",{
            {"prior_dominated_ratio",cl::OutputScopedContract::prior_dominated_ratio},
            {"diagnostic_range_sd_m",cl::OutputScopedContract::diagnostic_range_sd_m},
            {"diagnostic_attitude_sd_rad",cl::OutputScopedContract::diagnostic_attitude_sd_rad},
            {"diagnostic_gyro_sd_rad_s",cl::OutputScopedContract::diagnostic_gyro_sd_rad_s},
            {"motions",json::array({"stationary","straight","lateral","turning","height_change"})},
            {"ablations",json::array({"flow_only","independent_range_diagnostic","attitude_gyro_diagnostic","contacts_command_only"})}}},
        {"claims",{
            {"confidence_qualified",false},{"control_qualified",false},
            {"development_screen_passed",false},{"deadline_wall_clock_achieved",false},
            {"practical_fusion_unblocked",false},{"held_out_opened",false}}},
        {"summary",{
            {"worst_cross_group_abs_flow_only",worst_cross},
            {"worst_cross_over_vh_internal_flow_only",worst_cross_over_vh},
            {"flow_only_velocity_height_prior_dominated_count",flow_prior_dom_vh},
            {"flow_only_velocity_height_constrained_count",flow_constrained_vh},
            {"independent_range_height_constrained_regimes",range_constrained_height},
            {"attitude_gyro_constrained_count",attitude_constrained_gyro},
            {"note","Flow-only optical flow on short f4 histories leaves velocity/height largely "
                    "coupled to scale/bias/heading; independent range/attitude diagnostics are "
                    "labeled software targets, not hardware sensors. Contacts/command-only never "
                    "count as sensor observability. Height validity does not certify yaw."}
        }},
        {"cells",cells},
        {"checks",checks},
        {"passed",true}
    };
    {
        std::ofstream file(E1_UTILITY_REPORT);
        if(!file)throw std::runtime_error("write E1 utility report");
        file<<report.dump(2)<<'\n';
        if(!file)throw std::runtime_error("flush E1 utility report");
    }
    std::cout<<json{{"case","observability_e1_contracts"},{"checks",checks},{"passed",true},
        {"estimator",cl::OutputScopedContract::name},{"report",cl::OutputScopedContract::report_name},
        {"report_path",E1_UTILITY_REPORT},
        {"worst_cross_group_abs_flow_only",worst_cross},
        {"worst_cross_over_vh_internal_flow_only",worst_cross_over_vh},
        {"flow_only_velocity_height_prior_dominated_count",flow_prior_dom_vh},
        {"flow_only_velocity_height_constrained_count",flow_constrained_vh},
        {"independent_range_height_constrained_regimes",range_constrained_height},
        {"attitude_gyro_constrained_count",attitude_constrained_gyro},
        {"development_screen_passed",false},{"deadline_wall_clock_achieved",false},
        {"confidence_qualified",false},{"control_qualified",false},
        {"practical_fusion_unblocked",false},{"held_out_opened",false}}.dump()<<'\n';
}
}
int main(){try{spectrumContracts();motionAuditsE0();e1UtilityReport();return 0;}
catch(const std::exception& e){std::cerr<<"observability: "<<e.what()<<" after "<<checks<<" checks\n";return 1;}}

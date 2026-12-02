// Header guard
#ifndef HEXAPOD_SERVER_HPP
#define HEXAPOD_SERVER_HPP
#include "serialCommsServer.hpp"
#include "local_map.hpp"
#include "local_planner.hpp"
#include "control_config.hpp"
#include "types.hpp"
#include "config_validation.hpp"


struct ParsedToml
{
  std::string runtimeMode{"serial"};

  std::string serialDevice{"/dev/ttyACM0"};
  int baudRate{115200};
  int timeout{100};
  std::vector<float> minMaxPulses{};

  double simInitialVoltageV{12.0};
  double simInitialCurrentA{1.0};
  double simResponseRateHz{50.0};
  bool simDropBus{false};
  bool simLowVoltage{false};
  bool simHighCurrent{false};

  std::string physicsSimHost{"127.0.0.1"};
  int physicsSimPort{9871};
  int physicsSimSolverIterations{24};
  int physicsSimSolverMode{1};
  double physicsSimProximalMu{1.0e-6};
  double physicsSimAbsoluteTolerance{1.0e-8};
  double physicsSimRelativeTolerance{1.0e-6};
  double physicsSimContactRegularization{1.0e-10};

  std::string logFilePath{"app.log"};
  bool logToFile{true};
  std::string replayLogFilePath{};
  bool replayLogToFile{false};
  std::string telemetryHost{"127.0.0.1"};
  int telemetryPort{9870};
  double telemetryPublishRateHz{30.0};
  double telemetryGeometryResendIntervalSec{1.0};

  bool telemetryEnabled{false};
  std::string telemetryUdpHost{"127.0.0.1"};
  int telemetryUdpPort{9870};
  int telemetryPublishPeriodMs{50};
  int telemetryGeometryRefreshPeriodMs{2000};

  int busLoopPeriodUs{2000};
  int estimatorLoopPeriodUs{2000};
  int controlLoopPeriodUs{4000};
  int safetyLoopPeriodUs{2000};
  int diagnosticsPeriodMs{500};
  int commandRefreshPeriodMs{100};
  int standSettlingDelayMs{2000};
  double maxTiltRad{0.70};
  double rapidBodyRateRadps{0.0};
  int rapidBodyRateMaxContacts{2};
  uint64_t commandTimeoutUs{300000};
  uint64_t estimatorMaxAgeUs{300000};
  uint64_t intentMaxAgeUs{300000};
  bool estimatorRequireTimestamp{true};
  bool estimatorRequireSampleId{true};
  bool estimatorRequireMonotonicSampleId{true};
  bool intentRequireTimestamp{true};
  bool intentRequireSampleId{true};
  bool intentRequireMonotonicSampleId{true};
  bool investigationDisableTerrainStanceBias{false};
  bool investigationDisableTerrainSwingClearance{false};
  bool investigationDisableTerrainSwingXYNudge{false};
  bool investigationDisableStanceTiltLeveling{false};
  bool investigationSuppressFusionCorrections{false};
  bool investigationSuppressFusionResets{false};
  bool locomotionFeasibilityTelemetry{true};
  bool locomotionFeasibilityRecovery{false};
  bool locomotionFeasibilityLiftGating{false};
  bool locomotionContactModePlanning{false};
  bool locomotionHeightPolicy{false};
  std::string locomotionControlMarginSource{"nominal"};
  double fallbackSpeedMag{0.01};
  double gaitTransitionBlendS{0.35};
  double gaitNominalPlanarSpeedMps{0.25};
  double gaitNominalYawRateRadps{0.5};
  double gaitTurnNominalRadiusM{0.11};
  double footEstimatorBlend{0.35};
  double swingHeightScale{1.0};
  double swingEaseMin{0.40};
  double swingEaseMax{1.0};
  double minBusVoltageV{10.5};
  double maxBusCurrentA{25.0};
  int minFootContacts{0};
  int maxFootContacts{kNumLegs};
  double bodyHeightCollapseMarginM{0.0};
  double bodyHeightCollapseMinSafeM{0.0};
  int bodyHeightCollapseMaxContacts{2};

  /** Optional NavLocomotionBridge body-frame position I outer loop; 0 = off. Ki in 1/s. */
  double navBodyFrameIntegralKiFwdPerS{0.0};
  double navBodyFrameIntegralKiLatPerS{0.0};
  /** Integral clamp per axis (m*s); 0 = no clamp in bridge. */
  double navBodyFrameIntegralAbsCapMetersSeconds{0.0};
  /** Opt-in live nav_executable adapter for nav.goto; default false. */
  bool navExecutableFootholdsLive{false};
  /** Opt-in live terrain observation + foothold admission proposals; default false. */
  bool navTerrainFootholdLive{false};
  /** Opt-in live §6.4 gait/obstacle recovery proposals; default false. */
  bool navObstacleRecoveryLive{false};
  double governorLowSpeedPlanarCutoffMps{control_config::kDefaultGovernorLowSpeedPlanarCutoffMps};
  double governorLowSpeedYawCutoffRadps{control_config::kDefaultGovernorLowSpeedYawCutoffRadps};
  double governorStartupSupportMarginM{control_config::kDefaultGovernorStartupSupportMarginM};
  double governorSupportMarginSoftM{control_config::kDefaultGovernorSupportMarginSoftM};
  double governorSupportMarginHardM{control_config::kDefaultGovernorSupportMarginHardM};
  double governorTiltSoftRad{control_config::kDefaultGovernorTiltSoftRad};
  double governorTiltHardRad{control_config::kDefaultGovernorTiltHardRad};
  double governorBodyRateSoftRadps{control_config::kDefaultGovernorBodyRateSoftRadps};
  double governorBodyRateHardRadps{control_config::kDefaultGovernorBodyRateHardRadps};
  double governorFusionTrustSoft{control_config::kDefaultGovernorFusionTrustSoft};
  double governorFusionTrustHard{control_config::kDefaultGovernorFusionTrustHard};
  double governorContactMismatchSoft{control_config::kDefaultGovernorContactMismatchSoft};
  double governorContactMismatchHard{control_config::kDefaultGovernorContactMismatchHard};
  double governorCommandAccelSoftMps2{control_config::kDefaultGovernorCommandAccelSoftMps2};
  double governorCommandAccelHardMps2{control_config::kDefaultGovernorCommandAccelHardMps2};
  double governorLowSpeedMinScale{control_config::kDefaultGovernorLowSpeedMinScale};
  double governorActiveMinScale{control_config::kDefaultGovernorActiveMinScale};
  double governorLowSpeedCadenceMinScale{control_config::kDefaultGovernorLowSpeedCadenceMinScale};
  double governorActiveCadenceMinScale{control_config::kDefaultGovernorActiveCadenceMinScale};
  double governorBodyHeightSquatMaxM{control_config::kDefaultGovernorBodyHeightSquatMaxM};
  double governorBodyHeightSquatSeverityThreshold{control_config::kDefaultGovernorBodyHeightSquatSeverityThreshold};
  double governorSwingFloorBoostM{control_config::kDefaultGovernorSwingFloorBoostM};
  int localMapWidthCells{kDefaultLocalMapWidthCells};
  int localMapHeightCells{kDefaultLocalMapHeightCells};
  double localMapResolutionM{kDefaultLocalMapResolutionM};
  double localMapObstacleInflationRadiusM{kDefaultLocalMapObstacleInflationRadiusM};
  double localMapSafetyMarginM{kDefaultLocalMapSafetyMarginM};
  double localMapObservationTimeoutS{kDefaultLocalMapObservationTimeoutS};
  double localMapObservationDecayS{kDefaultLocalMapObservationDecayS};
  double localPlannerReplanPeriodS{kDefaultLocalPlannerReplanPeriodS};
  double localPlannerSearchHorizonM{kDefaultLocalPlannerSearchHorizonM};
  int localPlannerSearchNodeBudget{kDefaultLocalPlannerSearchNodeBudget};
  int localPlannerMaxOutputWaypoints{kDefaultLocalPlannerMaxOutputWaypoints};
  int localPlannerSegmentCellHorizon{kDefaultLocalPlannerSegmentCellHorizon};
  double localPlannerBlockedTimeoutS{kDefaultLocalPlannerBlockedTimeoutS};

  double footTerrainSwingMarginM{0.018};
  double footTerrainSwingMaxLiftM{0.040};
  double footTerrainSwingBlend{0.55};
  double footTerrainStancePlaneBlend{0.35};
  double footTerrainStancePlaneDzMaxM{0.012};
  int footTerrainStanceGroundMinSamples{2};
  double footTerrainSwingXYNudgeMaxM{0.018};
  int footTerrainSwingXYNudgeWindowCells{2};
  double footTerrainSwingXYNudgeTauMin{0.55};
  double footTerrainSwingXYNudgeBlend{0.60};
  int fusionContactDebounceSamples{2};
  int fusionTouchdownWindowMs{120};
  int fusionContactHoldWindowMs{250};
  double fusionContactRiseTauS{control_config::kDefaultFusionContactRiseTauS};
  double fusionContactDecayTauS{control_config::kDefaultFusionContactDecayTauS};
  double fusionLiftoffGraceS{control_config::kDefaultFusionLiftoffGraceS};
  double fusionTouchdownConfirmS{control_config::kDefaultFusionTouchdownConfirmS};
  double fusionTrustDecayPerMismatch{0.18};
  double fusionPredictiveTrustBias{0.80};
  double fusionSoftPoseResyncM{0.04};
  double fusionHardPoseResyncM{0.14};
  double fusionSoftOrientationResyncRad{0.18};
  double fusionHardOrientationResyncRad{0.45};
  double fusionSoftContactMismatchRatio{0.17};
  double fusionHardContactMismatchRatio{0.42};
  int fusionCorrectionHoldSamples{3};
  double fusionCorrectionStrongReleaseFactor{0.72};
  double fusionCorrectionSoftReleaseFactor{0.84};

  bool gravityFeedforwardEnabled{false};
  double gravityFeedforwardMaxGyroRadps{control_config::kDefaultGravityFeedforwardMaxGyroRadps};
  double gravityFeedforwardAccelNormMarginMps2{control_config::kDefaultGravityFeedforwardAccelNormMarginMps2};
  double gravityFeedforwardScaleCoxa{control_config::kDefaultGravityFeedforwardScaleCoxa};
  double gravityFeedforwardScaleFemur{control_config::kDefaultGravityFeedforwardScaleFemur};
  double gravityFeedforwardScaleTibia{control_config::kDefaultGravityFeedforwardScaleTibia};
  bool gravityFeedforwardIncludeFootReaction{true};
  bool gravityFeedforwardIncludeSelfWeight{false};
  double gravityFeedforwardStiffnessGainScale{control_config::kDefaultGravityFeedforwardStiffnessGainScale};
  double gravityFeedforwardDeltaLpfTauS{control_config::kDefaultGravityFeedforwardDeltaLpfTauS};
  double gravityFeedforwardMaxDeltaCoxaRad{control_config::kDefaultGravityFeedforwardMaxDeltaCoxaRad};
  double gravityFeedforwardMaxDeltaFemurRad{control_config::kDefaultGravityFeedforwardMaxDeltaFemurRad};
  double gravityFeedforwardMaxDeltaTibiaRad{control_config::kDefaultGravityFeedforwardMaxDeltaTibiaRad};

  double coxaLengthM{0.043};
  double femurLengthM{0.060};
  double tibiaLengthM{0.104};
  std::vector<double> mountAnglesDeg{};
  std::vector<Vec3> coxaOffsetsM{};
  double coxaAttachDeg{0.0};
  std::vector<double> femurAttachDeg{};
  std::vector<double> tibiaAttachDeg{};
  std::vector<double> sideSign{};
  double bodyToBottomM{0.040};
  std::vector<Vec3> servoDynamicsPositiveTauS{};
  std::vector<Vec3> servoDynamicsPositiveVmaxRadps{};
  std::vector<Vec3> servoDynamicsNegativeTauS{};
  std::vector<Vec3> servoDynamicsNegativeVmaxRadps{};
  std::vector<config_validation::ConfigDiagnostic> diagnostics{};
};

bool tomlParser(std::string filename,  ParsedToml& out);

#endif  // #ifndef HEXAPOD_SERVER_HPP

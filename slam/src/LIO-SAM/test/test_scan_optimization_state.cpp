#include <limits>

#include <gtest/gtest.h>

#include "scan_optimization_state.hpp"

namespace
{
constexpr int kMinimumCorrespondences = 50;

lio_sam::ScanOptimizationResult result(
    lio_sam::ScanOptimizationStatus status,
    int selected_features,
    double residual)
{
    lio_sam::ScanOptimizationResult value;
    value.status = status;
    value.iterations = 1;
    value.selected_features = selected_features;
    value.mean_abs_residual = residual;
    return value;
}

TEST(ScanOptimizationState, BootstrapCommitsOnlyTheInitialKeyframe)
{
    const auto decision = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::BOOTSTRAP, 0,
            std::numeric_limits<double>::quiet_NaN()),
        kMinimumCorrespondences, true, true);

    EXPECT_FALSE(decision.accepted);
    EXPECT_TRUE(decision.commit_keyframe);
    EXPECT_FALSE(decision.counts_as_rejection);
}

TEST(ScanOptimizationState, BootstrapRejectsANonfiniteInitialPrediction)
{
    const auto decision = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::BOOTSTRAP, 0,
            std::numeric_limits<double>::quiet_NaN()),
        kMinimumCorrespondences, false, false);

    EXPECT_FALSE(decision.accepted);
    EXPECT_FALSE(decision.commit_keyframe);
    EXPECT_TRUE(decision.counts_as_rejection);
}

TEST(ScanOptimizationState, AcceptsOnlyConvergedFiniteRotationInGateResult)
{
    const auto decision = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::CONVERGED, 50, 0.03),
        kMinimumCorrespondences, true, true);

    EXPECT_TRUE(decision.accepted);
    EXPECT_TRUE(decision.commit_keyframe);
    EXPECT_FALSE(decision.counts_as_rejection);
}

TEST(ScanOptimizationState, RejectsInsufficientCorrespondences)
{
    const auto decision = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::INSUFFICIENT, 49, 0.03),
        kMinimumCorrespondences, true, true);

    EXPECT_FALSE(decision.accepted);
    EXPECT_FALSE(decision.commit_keyframe);
    EXPECT_TRUE(decision.counts_as_rejection);

    const auto falsely_converged = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::CONVERGED, 49, 0.03),
        kMinimumCorrespondences, true, true);
    EXPECT_FALSE(falsely_converged.accepted);
    EXPECT_FALSE(falsely_converged.commit_keyframe);
}

TEST(ScanOptimizationState, RejectsIterationLimitAndTimeout)
{
    for (const auto status : {
        lio_sam::ScanOptimizationStatus::MAX_ITERATIONS,
        lio_sam::ScanOptimizationStatus::TIMEOUT,
        lio_sam::ScanOptimizationStatus::NO_IMPROVEMENT})
    {
        const auto decision = lio_sam::evaluateScanAcceptance(
            result(status, 1000, 0.03),
            kMinimumCorrespondences, true, true);
        EXPECT_FALSE(decision.accepted);
        EXPECT_FALSE(decision.commit_keyframe);
        EXPECT_TRUE(decision.counts_as_rejection);
    }
}

TEST(ScanOptimizationState, RejectsNonfiniteResidualAndCorrection)
{
    const auto nonfinite_residual = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::CONVERGED, 1000,
            std::numeric_limits<double>::quiet_NaN()),
        kMinimumCorrespondences, true, true);
    const auto nonfinite_correction = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::CONVERGED, 1000, 0.03),
        kMinimumCorrespondences, false, true);

    EXPECT_FALSE(nonfinite_residual.accepted);
    EXPECT_FALSE(nonfinite_residual.commit_keyframe);
    EXPECT_FALSE(nonfinite_correction.accepted);
    EXPECT_FALSE(nonfinite_correction.commit_keyframe);
}

TEST(ScanOptimizationState, RejectsCorrectionOutsideRotationSafetyGate)
{
    const auto decision = lio_sam::evaluateScanAcceptance(
        result(lio_sam::ScanOptimizationStatus::CONVERGED, 1000, 0.03),
        kMinimumCorrespondences, true, false);

    EXPECT_FALSE(decision.accepted);
    EXPECT_FALSE(decision.commit_keyframe);
    EXPECT_TRUE(decision.counts_as_rejection);
}

TEST(ScanOptimizationState, ExposesStableDiagnosticNames)
{
    EXPECT_STREQ(
        lio_sam::scanOptimizationStatusName(
            lio_sam::ScanOptimizationStatus::CONVERGED),
        "CONVERGED");
    EXPECT_STREQ(
        lio_sam::scanOptimizationStatusName(
            lio_sam::ScanOptimizationStatus::INSUFFICIENT),
        "INSUFFICIENT");
    EXPECT_STREQ(
        lio_sam::scanOptimizationStatusName(
            lio_sam::ScanOptimizationStatus::MAX_ITERATIONS),
        "MAX_ITERATIONS");
    EXPECT_STREQ(
        lio_sam::scanOptimizationStatusName(
            lio_sam::ScanOptimizationStatus::NO_IMPROVEMENT),
        "NO_IMPROVEMENT");
}

TEST(ScanRejectionFault, PureTimeoutUsesOnlyTheHardPredictionLimit)
{
    bool timeout_only = true;
    int rejection_count = 0;
    for (int index = 0; index < 6; ++index)
    {
        timeout_only = lio_sam::updateScanRejectStreakTimeoutOnly(
            timeout_only, rejection_count, true);
        ++rejection_count;
    }

    const auto before_hard_limit = lio_sam::evaluateScanRejectionFault(
        true, timeout_only, rejection_count, 0.699, 3, 0.5, 1.0);
    EXPECT_TRUE(timeout_only);
    EXPECT_FALSE(before_hard_limit.short_quality_fault);
    EXPECT_FALSE(before_hard_limit.hard_prediction_fault);
    EXPECT_FALSE(before_hard_limit.fault);

    const auto at_hard_limit = lio_sam::evaluateScanRejectionFault(
        true, timeout_only, rejection_count, 1.0, 3, 0.5, 1.0);
    EXPECT_TRUE(at_hard_limit.hard_prediction_fault);
    EXPECT_TRUE(at_hard_limit.fault);
}

TEST(ScanRejectionFault, TimeoutThenInsufficientIsAQualityFailureStreak)
{
    bool timeout_only = true;
    int rejection_count = 0;
    for (const bool current_is_timeout : {true, true, false})
    {
        timeout_only = lio_sam::updateScanRejectStreakTimeoutOnly(
            timeout_only, rejection_count, current_is_timeout);
        ++rejection_count;
    }

    const auto decision = lio_sam::evaluateScanRejectionFault(
        true, timeout_only, rejection_count, 0.5, 3, 0.5, 1.0);
    EXPECT_FALSE(timeout_only);
    EXPECT_TRUE(decision.short_quality_fault);
    EXPECT_TRUE(decision.fault);
}

TEST(ScanRejectionFault, InsufficientThenTimeoutRemainsAQualityFailureStreak)
{
    bool timeout_only = true;
    int rejection_count = 0;
    for (const bool current_is_timeout : {false, true, true})
    {
        timeout_only = lio_sam::updateScanRejectStreakTimeoutOnly(
            timeout_only, rejection_count, current_is_timeout);
        ++rejection_count;
    }

    const auto decision = lio_sam::evaluateScanRejectionFault(
        true, timeout_only, rejection_count, 0.5, 3, 0.5, 1.0);
    EXPECT_FALSE(timeout_only);
    EXPECT_TRUE(decision.short_quality_fault);
    EXPECT_TRUE(decision.fault);
}

TEST(ScanRejectionFault, AcceptedScanResetsTheTimeoutClassification)
{
    const auto decision = lio_sam::evaluateScanRejectionFault(
        false, true, 0, 0.0, 3, 0.5, 1.0);
    EXPECT_FALSE(decision.short_quality_fault);
    EXPECT_FALSE(decision.hard_prediction_fault);
    EXPECT_FALSE(decision.fault);
}

TEST(ResidualImprovementTracker, StopsAfterTwoConsecutiveNonimprovements)
{
    lio_sam::ResidualImprovementTracker tracker(2, 0.001);

    EXPECT_FALSE(tracker.update(1.0));
    EXPECT_FALSE(tracker.update(0.99));
    EXPECT_EQ(tracker.noImprovementIterations(), 0);
    EXPECT_FALSE(tracker.update(0.9895));
    EXPECT_EQ(tracker.noImprovementIterations(), 1);
    EXPECT_TRUE(tracker.update(0.9900));
    EXPECT_EQ(tracker.noImprovementIterations(), 2);
}

TEST(ResidualImprovementTracker, MeaningfulImprovementResetsTheStreak)
{
    lio_sam::ResidualImprovementTracker tracker(2, 0.001);

    EXPECT_FALSE(tracker.update(1.0));
    EXPECT_FALSE(tracker.update(0.9995));
    EXPECT_EQ(tracker.noImprovementIterations(), 1);
    EXPECT_FALSE(tracker.update(0.9900));
    EXPECT_EQ(tracker.noImprovementIterations(), 0);
    EXPECT_FALSE(tracker.update(0.9895));
    EXPECT_EQ(tracker.noImprovementIterations(), 1);
}

TEST(ResidualImprovementTracker, StopsAfterFiveConsecutiveNonimprovements)
{
    lio_sam::ResidualImprovementTracker tracker(5, 0.001);

    EXPECT_FALSE(tracker.update(0.2));
    EXPECT_FALSE(tracker.update(0.1999));
    EXPECT_FALSE(tracker.update(0.1998));
    EXPECT_FALSE(tracker.update(0.1997));
    EXPECT_FALSE(tracker.update(0.1996));
    EXPECT_TRUE(tracker.update(0.1995));
    EXPECT_EQ(tracker.noImprovementIterations(), 5);
}

TEST(ResidualImprovementTracker, StallExitRequiresHighAbsoluteResidual)
{
    EXPECT_FALSE(lio_sam::shouldStopForNoImprovement(true, 0.0999, 0.1));
    EXPECT_TRUE(lio_sam::shouldStopForNoImprovement(true, 0.1, 0.1));
    EXPECT_TRUE(lio_sam::shouldStopForNoImprovement(true, 0.2, 0.1));
    EXPECT_FALSE(lio_sam::shouldStopForNoImprovement(false, 0.2, 0.1));
    EXPECT_FALSE(lio_sam::shouldStopForNoImprovement(
        true, std::numeric_limits<double>::quiet_NaN(), 0.1));
}
}  // namespace

#ifndef LIO_SAM__SCAN_OPTIMIZATION_STATE_HPP_
#define LIO_SAM__SCAN_OPTIMIZATION_STATE_HPP_

#include <algorithm>
#include <cmath>
#include <limits>

namespace lio_sam
{

enum class ScanOptimizationStatus
{
    NOT_RUN,
    BOOTSTRAP,
    CONVERGED,
    INSUFFICIENT,
    TIMEOUT,
    MAX_ITERATIONS,
    NO_IMPROVEMENT,
    NUMERIC_FAILURE,
};

struct ScanOptimizationResult
{
    ScanOptimizationStatus status = ScanOptimizationStatus::NOT_RUN;
    int iterations = 0;
    int selected_features = 0;
    double mean_abs_residual = std::numeric_limits<double>::quiet_NaN();
    double elapsed_ms = 0.0;
    int no_improvement_iterations = 0;
};

struct ScanAcceptanceDecision
{
    bool accepted = false;
    bool commit_keyframe = false;
    bool counts_as_rejection = true;
};

inline const char * scanOptimizationStatusName(ScanOptimizationStatus status)
{
    switch (status)
    {
        case ScanOptimizationStatus::NOT_RUN:
            return "NOT_RUN";
        case ScanOptimizationStatus::BOOTSTRAP:
            return "BOOTSTRAP";
        case ScanOptimizationStatus::CONVERGED:
            return "CONVERGED";
        case ScanOptimizationStatus::INSUFFICIENT:
            return "INSUFFICIENT";
        case ScanOptimizationStatus::TIMEOUT:
            return "TIMEOUT";
        case ScanOptimizationStatus::MAX_ITERATIONS:
            return "MAX_ITERATIONS";
        case ScanOptimizationStatus::NO_IMPROVEMENT:
            return "NO_IMPROVEMENT";
        case ScanOptimizationStatus::NUMERIC_FAILURE:
            return "NUMERIC_FAILURE";
    }
    return "UNKNOWN";
}

inline ScanAcceptanceDecision evaluateScanAcceptance(
    const ScanOptimizationResult & result,
    int minimum_correspondences,
    bool correction_finite,
    bool correction_within_gate)
{
    if (result.status == ScanOptimizationStatus::BOOTSTRAP)
    {
        // The first frame must initialize the graph and local map, but it is not
        // evidence that scan-to-map registration converged. Never initialize a
        // graph from a non-finite prediction.
        const bool bootstrap_valid = correction_finite && correction_within_gate;
        return ScanAcceptanceDecision{
            false, bootstrap_valid, !bootstrap_valid};
    }

    const bool converged =
        result.status == ScanOptimizationStatus::CONVERGED;
    const bool enough_correspondences =
        result.selected_features >= minimum_correspondences;
    const bool residual_finite = std::isfinite(result.mean_abs_residual);
    const bool accepted = converged && enough_correspondences &&
        residual_finite && correction_finite && correction_within_gate;
    return ScanAcceptanceDecision{accepted, accepted, !accepted};
}

class ResidualImprovementTracker
{
public:
    ResidualImprovementTracker(
        int no_improvement_limit,
        double minimum_relative_improvement)
    : no_improvement_limit_(std::max(1, no_improvement_limit)),
      minimum_relative_improvement_(
          std::max(0.0, minimum_relative_improvement))
    {
    }

    bool update(double residual)
    {
        if (!has_previous_residual_)
        {
            previous_residual_ = residual;
            has_previous_residual_ = true;
            no_improvement_iterations_ = 0;
            return false;
        }

        const double denominator = std::max(
            std::abs(previous_residual_),
            std::numeric_limits<double>::epsilon());
        const double relative_improvement =
            (previous_residual_ - residual) / denominator;
        if (relative_improvement >= minimum_relative_improvement_)
            no_improvement_iterations_ = 0;
        else
            ++no_improvement_iterations_;

        previous_residual_ = residual;
        return no_improvement_iterations_ >= no_improvement_limit_;
    }

    int noImprovementIterations() const
    {
        return no_improvement_iterations_;
    }

private:
    int no_improvement_limit_;
    double minimum_relative_improvement_;
    bool has_previous_residual_ = false;
    double previous_residual_ = std::numeric_limits<double>::quiet_NaN();
    int no_improvement_iterations_ = 0;
};

inline bool shouldStopForNoImprovement(
    bool improvement_stalled,
    double mean_abs_residual,
    double minimum_residual)
{
    return improvement_stalled &&
        std::isfinite(mean_abs_residual) &&
        std::isfinite(minimum_residual) &&
        mean_abs_residual >= std::max(0.0, minimum_residual);
}

}  // namespace lio_sam

#endif  // LIO_SAM__SCAN_OPTIMIZATION_STATE_HPP_

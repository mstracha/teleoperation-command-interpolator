#include "teleoperation/QuinticSegment.hpp"

#include <cmath>

namespace teleoperation
{
    namespace
    {
        bool isFinite(const QuinticBoundaryState &state) noexcept
        {
            return std::isfinite(state.position) && std::isfinite(state.velocity) &&
                   std::isfinite(state.acceleration);
        }

        bool isFinite(const QuinticSample &sample) noexcept
        {
            return std::isfinite(sample.position) && std::isfinite(sample.velocity) &&
                   std::isfinite(sample.acceleration) && std::isfinite(sample.jerk);
        }

        bool scaleByDuration(double value, double duration, std::size_t power,
                             double &scaled) noexcept
        {
            scaled = value;

            for (std::size_t index = 0; index < power; ++index)
            {
                if (scaled == 0.0)
                {
                    return true;
                }

                scaled *= duration;

                if (!std::isfinite(scaled))
                {
                    return false;
                }
            }

            return true;
        }

        bool unscaleByDuration(double value, double duration, std::size_t power,
                               double &unscaled) noexcept
        {
            unscaled = value;

            for (std::size_t index = 0; index < power; ++index)
            {
                unscaled /= duration;

                if (!std::isfinite(unscaled) || (value != 0.0 && unscaled == 0.0))
                {
                    return false;
                }
            }

            double recovered = 0.0;

            if (!scaleByDuration(unscaled, duration, power, recovered))
            {
                return false;
            }

            constexpr double RelativeRecoveryTolerance = 1.0e-10;
            const double recovery_tolerance =
                RelativeRecoveryTolerance * std::fmax(1.0, std::abs(value));
            return std::abs(recovered - value) <= recovery_tolerance;
        }

        double evaluateAcceleration(const std::array<double, 6> &coefficients,
                                    double time) noexcept
        {
            return ((20.0 * coefficients[5] * time + 12.0 * coefficients[4]) * time +
                    6.0 * coefficients[3]) *
                       time +
                   2.0 * coefficients[2];
        }

        bool losesSubnormalBoundary(double requested, double represented) noexcept
        {
            return std::fpclassify(requested) == FP_SUBNORMAL && represented != requested;
        }
    }

    QuinticConfigurationResult QuinticSegment::configure(const QuinticBoundaryState &start,
                                                         const QuinticBoundaryState &end,
                                                         double duration_seconds) noexcept
    {
        configured_ = false;
        duration_seconds_ = 0.0;

        if (!std::isfinite(duration_seconds) || duration_seconds <= 0.0)
        {
            return QuinticConfigurationResult::InvalidDuration;
        }

        if (!isFinite(start) || !isFinite(end))
        {
            return QuinticConfigurationResult::NonFiniteBoundary;
        }

        std::array<double, 6> coefficients{};
        coefficients[0] = start.position;
        coefficients[1] = start.velocity;
        coefficients[2] = 0.5 * start.acceleration;

        const bool exact_constant = start.position == end.position && start.velocity == 0.0 &&
                                    end.velocity == 0.0 && start.acceleration == 0.0 &&
                                    end.acceleration == 0.0;

        if (!exact_constant)
        {
            const double position_delta = end.position - start.position;
            double start_velocity_normalized = 0.0;
            double end_velocity_normalized = 0.0;
            double start_acceleration_normalized = 0.0;
            double end_acceleration_normalized = 0.0;

            if (!std::isfinite(position_delta) ||
                !scaleByDuration(start.velocity, duration_seconds, 1,
                                 start_velocity_normalized) ||
                !scaleByDuration(end.velocity, duration_seconds, 1,
                                 end_velocity_normalized) ||
                !scaleByDuration(start.acceleration, duration_seconds, 2,
                                 start_acceleration_normalized) ||
                !scaleByDuration(end.acceleration, duration_seconds, 2,
                                 end_acceleration_normalized))
            {
                return QuinticConfigurationResult::NonFiniteCoefficients;
            }

            const std::array<double, 3> normalized_high_order{
                10.0 * position_delta - 6.0 * start_velocity_normalized -
                    4.0 * end_velocity_normalized - 1.5 * start_acceleration_normalized +
                    0.5 * end_acceleration_normalized,
                -15.0 * position_delta + 8.0 * start_velocity_normalized +
                    7.0 * end_velocity_normalized + 1.5 * start_acceleration_normalized -
                    end_acceleration_normalized,
                6.0 * position_delta - 3.0 * start_velocity_normalized -
                    3.0 * end_velocity_normalized - 0.5 * start_acceleration_normalized +
                    0.5 * end_acceleration_normalized};

            for (std::size_t index = 0; index < normalized_high_order.size(); ++index)
            {
                if (!std::isfinite(normalized_high_order[index]) ||
                    !unscaleByDuration(normalized_high_order[index], duration_seconds, index + 3,
                                       coefficients[index + 3]))
                {
                    return QuinticConfigurationResult::NonFiniteCoefficients;
                }
            }
        }

        for (double coefficient : coefficients)
        {
            if (!std::isfinite(coefficient))
            {
                return QuinticConfigurationResult::NonFiniteCoefficients;
            }
        }

        const double represented_start_acceleration = evaluateAcceleration(coefficients, 0.0);
        const double represented_end_acceleration =
            evaluateAcceleration(coefficients, duration_seconds);

        if (losesSubnormalBoundary(start.acceleration, represented_start_acceleration) ||
            losesSubnormalBoundary(end.acceleration, represented_end_acceleration))
        {
            return QuinticConfigurationResult::NonFiniteCoefficients;
        }

        coefficients_ = coefficients;
        duration_seconds_ = duration_seconds;
        configured_ = true;
        return QuinticConfigurationResult::Success;
    }

    QuinticEvaluationResult QuinticSegment::evaluate(double elapsed_seconds,
                                                     QuinticSample &sample) const noexcept
    {
        if (!configured_)
        {
            return QuinticEvaluationResult::NotConfigured;
        }

        if (!std::isfinite(elapsed_seconds))
        {
            return QuinticEvaluationResult::NonFiniteTime;
        }

        if (elapsed_seconds < 0.0)
        {
            return QuinticEvaluationResult::TimeBeforeSegment;
        }

        if (elapsed_seconds > duration_seconds_)
        {
            return QuinticEvaluationResult::TimeAfterSegment;
        }

        const double time = elapsed_seconds;
        const double a0 = coefficients_[0];
        const double a1 = coefficients_[1];
        const double a2 = coefficients_[2];
        const double a3 = coefficients_[3];
        const double a4 = coefficients_[4];
        const double a5 = coefficients_[5];

        QuinticSample evaluated{};

        evaluated.position = ((((a5 * time + a4) * time + a3) * time + a2) * time + a1) * time + a0;

        evaluated.velocity =
            (((5.0 * a5 * time + 4.0 * a4) * time + 3.0 * a3) * time + 2.0 * a2) * time + a1;

        evaluated.acceleration = evaluateAcceleration(coefficients_, time);

        evaluated.jerk = (60.0 * a5 * time + 24.0 * a4) * time + 6.0 * a3;

        if (!isFinite(evaluated))
        {
            return QuinticEvaluationResult::NonFiniteSample;
        }

        sample = evaluated;
        return QuinticEvaluationResult::Success;
    }

    bool QuinticSegment::isConfigured() const noexcept
    {
        return configured_;
    }

    double QuinticSegment::durationSeconds() const noexcept
    {
        return duration_seconds_;
    }
}

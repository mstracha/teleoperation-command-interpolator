#include "teleoperation/QuinticValidator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace teleoperation
{
    namespace
    {
        constexpr std::size_t MaximumPolynomialDegree = 5;
        constexpr std::size_t MaximumRootCount = MaximumPolynomialDegree;
        constexpr std::size_t BisectionIterations = 80;

        struct Polynomial
        {
            // Coefficients are stored in ascending power order.
            std::array<double, MaximumPolynomialDegree + 1> coefficients{};
            std::size_t degree{0};
        };

        struct Interval
        {
            double lower;
            double upper;
        };

        struct RootSet
        {
            std::array<Interval, MaximumRootCount> brackets{};
            std::size_t count{0};
            bool succeeded{true};
        };

        bool normalize(Polynomial &polynomial) noexcept
        {
            while (polynomial.degree > 0 && polynomial.coefficients[polynomial.degree] == 0.0)
            {
                --polynomial.degree;
            }

            double maximum_magnitude = 0.0;

            for (std::size_t coefficient_index = 0; coefficient_index <= polynomial.degree;
                 ++coefficient_index)
            {
                const double coefficient = polynomial.coefficients[coefficient_index];

                if (!std::isfinite(coefficient))
                {
                    return false;
                }

                maximum_magnitude = std::max(maximum_magnitude, std::abs(coefficient));
            }

            if (maximum_magnitude == 0.0)
            {
                polynomial.degree = 0;
                polynomial.coefficients.fill(0.0);
                return true;
            }

            for (std::size_t coefficient_index = 0; coefficient_index <= polynomial.degree;
                 ++coefficient_index)
            {
                double &coefficient = polynomial.coefficients[coefficient_index];
                const double normalized = coefficient / maximum_magnitude;
                if (coefficient != 0.0 && normalized == 0.0)
                {
                    return false;
                }
                coefficient = normalized;
            }

            return true;
        }

        double down(double value) noexcept
        {
            return std::nextafter(value, -std::numeric_limits<double>::infinity());
        }

        double up(double value) noexcept
        {
            return std::nextafter(value, std::numeric_limits<double>::infinity());
        }

        Interval evaluateRange(const Polynomial &polynomial, Interval time) noexcept
        {
            const double leading = polynomial.coefficients[polynomial.degree];
            Interval range{leading, leading};

            for (std::size_t coefficient_index = polynomial.degree; coefficient_index > 0;
                 --coefficient_index)
            {
                const double coefficient = polynomial.coefficients[coefficient_index - 1];
                const double lower_time = range.lower < 0.0 ? time.upper : time.lower;
                const double upper_time = range.upper < 0.0 ? time.lower : time.upper;
                range.lower = down(down(range.lower * lower_time) + coefficient);
                range.upper = up(up(range.upper * upper_time) + coefficient);
            }

            return range;
        }

        Polynomial derivativeOf(const Polynomial &polynomial) noexcept
        {
            Polynomial derivative{};

            if (polynomial.degree == 0)
            {
                return derivative;
            }

            derivative.degree = polynomial.degree - 1;

            for (std::size_t coefficient_index = 1; coefficient_index <= polynomial.degree;
                 ++coefficient_index)
            {
                derivative.coefficients[coefficient_index - 1] =
                    static_cast<double>(coefficient_index) *
                    polynomial.coefficients[coefficient_index];
            }

            return derivative;
        }

        double signErrorBound(const Polynomial &polynomial, double time) noexcept
        {
            double magnitude = std::abs(polynomial.coefficients[polynomial.degree]);
            for (std::size_t i = polynomial.degree; i > 0; --i)
            {
                magnitude = magnitude * time + std::abs(polynomial.coefficients[i - 1]);
            }
            // Bound rounding relative to the terms at this time, including the
            // duration scaling, normalization, and derivative construction.
            constexpr double ErrorFactor = 32.0 * std::numeric_limits<double>::epsilon();
            return ErrorFactor * magnitude + 1024.0 * std::numeric_limits<double>::denorm_min();
        }

        int signAt(const Polynomial &polynomial, double time) noexcept
        {
            double value = polynomial.coefficients[polynomial.degree];
            for (std::size_t i = polynomial.degree; i > 0; --i)
            {
                value = value * time + polynomial.coefficients[i - 1];
            }

            const double error = signErrorBound(polynomial, time);
            return value > error ? 1 : (value < -error ? -1 : 0);
        }

        bool addBracket(RootSet &roots, Interval bracket) noexcept
        {
            if (roots.count > 0 && bracket.lower <= roots.brackets[roots.count - 1].upper)
            {
                Interval &previous = roots.brackets[roots.count - 1];
                previous.upper = std::max(previous.upper, bracket.upper);
                return true;
            }

            if (roots.count >= roots.brackets.size())
            {
                return false;
            }

            roots.brackets[roots.count] = bracket;
            ++roots.count;
            return true;
        }

        bool isolateMonotoneRoots(const Polynomial &polynomial, double left, double right,
                                  RootSet &roots) noexcept
        {
            int left_sign = signAt(polynomial, left);
            int right_sign = signAt(polynomial, right);
            if (left_sign != 0 && left_sign == right_sign)
            {
                return true;
            }

            const auto narrowAt = [&](double time) noexcept
            {
                if (time <= left || time >= right)
                {
                    return false;
                }

                const int sign = signAt(polynomial, time);
                if (sign == 0)
                {
                    return false;
                }

                if (sign == left_sign || (left_sign == 0 && sign != right_sign))
                {
                    left = time;
                    left_sign = sign;
                }
                else
                {
                    right = time;
                    right_sign = sign;
                }
                return true;
            };

            // A small residual does not locate the root in time. Try points on
            // either side of an uncertain midpoint while keeping the bracket.
            for (std::size_t i = 0; i < BisectionIterations && (left_sign != 0 || right_sign != 0);
                 ++i)
            {
                const double width = right - left;
                if (!narrowAt(left + 0.5 * width) && !narrowAt(left + 0.25 * width) &&
                    !narrowAt(right - 0.25 * width))
                {
                    break;
                }
            }

            return addBracket(roots, {left, right});
        }

        RootSet findRootsOnUnitInterval(Polynomial polynomial) noexcept
        {
            RootSet roots{};

            while (polynomial.degree > 0 && polynomial.coefficients[polynomial.degree] == 0.0)
            {
                --polynomial.degree;
            }

            // Zero roots are already checked at the segment endpoint and do
            // not partition the open interval. Remove their exact factors.
            while (polynomial.degree > 0 && polynomial.coefficients[0] == 0.0)
            {
                for (std::size_t i = 0; i < polynomial.degree; ++i)
                {
                    polynomial.coefficients[i] = polynomial.coefficients[i + 1];
                }
                --polynomial.degree;
            }

            if (polynomial.degree == 0)
            {
                return roots;
            }

            if (polynomial.degree == 1)
            {
                roots.succeeded = isolateMonotoneRoots(polynomial, 0.0, 1.0, roots);
                return roots;
            }

            const RootSet critical_points = findRootsOnUnitInterval(derivativeOf(polynomial));

            if (!critical_points.succeeded)
            {
                roots.succeeded = false;
                return roots;
            }

            double left = 0.0;
            for (std::size_t root_index = 0; root_index < critical_points.count; ++root_index)
            {
                const Interval critical = critical_points.brackets[root_index];
                if (left < critical.lower &&
                    !isolateMonotoneRoots(polynomial, left, critical.lower, roots))
                {
                    roots.succeeded = false;
                    return roots;
                }

                const Interval range = evaluateRange(polynomial, critical);
                const double error = signErrorBound(polynomial, critical.upper);
                if (range.lower <= error && range.upper >= -error && !addBracket(roots, critical))
                {
                    roots.succeeded = false;
                    return roots;
                }
                left = critical.upper;
            }

            roots.succeeded = left == 1.0 || isolateMonotoneRoots(polynomial, left, 1.0, roots);
            return roots;
        }

        bool isFinite(const JointLimit &limits) noexcept
        {
            return std::isfinite(limits.minimum_position) &&
                   std::isfinite(limits.maximum_position) &&
                   std::isfinite(limits.minimum_velocity) &&
                   std::isfinite(limits.maximum_velocity) &&
                   std::isfinite(limits.minimum_acceleration) &&
                   std::isfinite(limits.maximum_acceleration) &&
                   std::isfinite(limits.minimum_jerk) && std::isfinite(limits.maximum_jerk);
        }

        bool hasOrderedBounds(const JointLimit &limits) noexcept
        {
            return limits.minimum_position <= limits.maximum_position &&
                   limits.minimum_velocity <= limits.maximum_velocity &&
                   limits.minimum_acceleration <= limits.maximum_acceleration &&
                   limits.minimum_jerk <= limits.maximum_jerk;
        }

        enum class Quantity : std::uint8_t
        {
            Position,
            Velocity,
            Acceleration,
            Jerk
        };

        double quantityValue(const QuinticSample &sample, Quantity quantity) noexcept
        {
            switch (quantity)
            {
                case Quantity::Position:
                    return sample.position;

                case Quantity::Velocity:
                    return sample.velocity;

                case Quantity::Acceleration:
                    return sample.acceleration;

                case Quantity::Jerk:
                    return sample.jerk;
            }

            return std::numeric_limits<double>::quiet_NaN();
        }

        QuinticValidationResult violationResult(Quantity quantity) noexcept
        {
            switch (quantity)
            {
                case Quantity::Position:
                    return QuinticValidationResult::PositionLimitExceeded;

                case Quantity::Velocity:
                    return QuinticValidationResult::VelocityLimitExceeded;

                case Quantity::Acceleration:
                    return QuinticValidationResult::AccelerationLimitExceeded;

                case Quantity::Jerk:
                    return QuinticValidationResult::JerkLimitExceeded;
            }

            return QuinticValidationResult::NumericalFailure;
        }

        QuinticValidationStatus validateQuantity(const QuinticSegment &segment,
                                                 const Polynomial &extrema_polynomial,
                                                 const std::array<double, MaximumPolynomialDegree + 1>
                                                     &position_coefficients,
                                                 Quantity quantity, double minimum,
                                                 double maximum) noexcept
        {
            const RootSet extrema = findRootsOnUnitInterval(extrema_polynomial);

            if (!extrema.succeeded)
            {
                return {QuinticValidationResult::NumericalFailure, 0.0, 0.0};
            }

            const auto checkSample = [&](double time_seconds) noexcept -> QuinticValidationStatus
            {
                QuinticSample sample{};

                if (segment.evaluate(time_seconds, sample) != QuinticEvaluationResult::Success)
                {
                    return {QuinticValidationResult::NumericalFailure, time_seconds, 0.0};
                }

                const double value = quantityValue(sample, quantity);

                if (!std::isfinite(value))
                {
                    return {QuinticValidationResult::NumericalFailure, time_seconds, value};
                }

                if (value < minimum || value > maximum)
                {
                    return {violationResult(quantity), time_seconds, value};
                }
                return {};
            };

            const QuinticValidationStatus start_status = checkSample(0.0);
            if (!start_status.succeeded())
            {
                return start_status;
            }

            const auto order = static_cast<std::size_t>(quantity);
            Polynomial physical_quantity{};
            physical_quantity.degree = MaximumPolynomialDegree - order;
            for (std::size_t i = order; i <= MaximumPolynomialDegree; ++i)
            {
                std::size_t factor = 1;
                for (std::size_t j = 0; j < order; ++j)
                {
                    factor *= i - j;
                }
                physical_quantity.coefficients[i - order] =
                    static_cast<double>(factor) * position_coefficients[i];
            }

            const double duration = segment.durationSeconds();
            for (std::size_t i = 0; i < extrema.count; ++i)
            {
                const Interval bracket = extrema.brackets[i];
                const double lower = bracket.lower * duration;
                const double upper = bracket.upper * duration;
                const double midpoint = lower + 0.5 * (upper - lower);
                const QuinticValidationStatus status = checkSample(midpoint);
                if (!status.succeeded())
                {
                    return status;
                }

                // A safe midpoint alone cannot clear the rest of the bracket.
                const Interval physical_time{std::max(0.0, down(lower)),
                                             std::min(duration, up(upper))};
                const Interval range = evaluateRange(physical_quantity, physical_time);
                if (!(range.lower >= minimum && range.upper <= maximum))
                {
                    return {QuinticValidationResult::NumericalFailure, midpoint, 0.0};
                }
            }

            return checkSample(duration);
        }
    }

    QuinticValidationStatus QuinticValidator::validate(const QuinticSegment &segment,
                                                       const JointLimit &limits) noexcept
    {
        if (!segment.configured_)
        {
            return {QuinticValidationResult::NotConfigured, 0.0, 0.0};
        }

        if (!isFinite(limits) || !hasOrderedBounds(limits))
        {
            return {QuinticValidationResult::InvalidLimits, 0.0, 0.0};
        }

        Polynomial normalized_position{};
        normalized_position.degree = MaximumPolynomialDegree;

        for (std::size_t coefficient_index = 0; coefficient_index <= MaximumPolynomialDegree;
             ++coefficient_index)
        {
            double normalized_coefficient = segment.coefficients_[coefficient_index];

            for (std::size_t power_index = 0;
                 power_index < coefficient_index && segment.duration_seconds_ != 1.0;
                 ++power_index)
            {
                if (normalized_coefficient == 0.0)
                {
                    break;
                }

                normalized_coefficient *= segment.duration_seconds_;

                // Subnormal rounding during scaling can be amplified by
                // later multiplications or by normalization.
                if (!std::isnormal(normalized_coefficient))
                {
                    return {QuinticValidationResult::NumericalFailure, 0.0, 0.0};
                }
            }

            normalized_position.coefficients[coefficient_index] = normalized_coefficient;
        }

        if (!normalize(normalized_position))
        {
            return {QuinticValidationResult::NumericalFailure, 0.0, 0.0};
        }

        const Polynomial normalized_velocity = derivativeOf(normalized_position);

        const Polynomial normalized_acceleration = derivativeOf(normalized_velocity);

        const Polynomial normalized_jerk = derivativeOf(normalized_acceleration);

        const Polynomial normalized_snap = derivativeOf(normalized_jerk);

        QuinticValidationStatus status =
            validateQuantity(segment, normalized_velocity, segment.coefficients_, Quantity::Position,
                             limits.minimum_position, limits.maximum_position);

        if (!status.succeeded())
        {
            return status;
        }

        status = validateQuantity(segment, normalized_acceleration, segment.coefficients_,
                                  Quantity::Velocity, limits.minimum_velocity, limits.maximum_velocity);

        if (!status.succeeded())
        {
            return status;
        }

        status = validateQuantity(segment, normalized_jerk, segment.coefficients_,
                                  Quantity::Acceleration, limits.minimum_acceleration,
                                  limits.maximum_acceleration);

        if (!status.succeeded())
        {
            return status;
        }

        return validateQuantity(segment, normalized_snap, segment.coefficients_, Quantity::Jerk,
                                limits.minimum_jerk, limits.maximum_jerk);
    }
}

#ifndef MINIHEMA_LAUNCH__GYRO_BIAS_ESTIMATOR_HPP_
#define MINIHEMA_LAUNCH__GYRO_BIAS_ESTIMATOR_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace minihema_launch
{

/// Estimates the gyro bias while the robot is at rest.
/**
 * The bias is the mean of the last kWindow samples, all taken at rest. The caller says whether
 * the wheels are at rest; the samples must also be small and steady, so that a robot being
 * pushed, carried or still coasting does not end up in the bias. While the robot moves, the
 * last bias is kept.
 */
class GyroBiasEstimator
{
public:
  using Vector = std::array<double, 3>;

  static constexpr std::size_t kWindow = 60;  // samples: 3 s at 20 Hz
  static constexpr double kMaxRate = 0.1;     // rad/s: faster than any plausible bias
  static constexpr double kMaxSpread = 0.02;  // rad/s, max - min in the window

  /// Feed one sample. Returns true when the bias was updated.
  bool update(const Vector & gyro, bool wheels_at_rest)
  {
    const bool plausible = std::all_of(gyro.begin(), gyro.end(), [](double rate) {
      return std::isfinite(rate) && std::abs(rate) <= kMaxRate;
    });
    if (!wheels_at_rest || !plausible)
    {
      count_ = next_ = 0;
      return false;
    }

    window_[next_] = gyro;
    next_ = (next_ + 1) % kWindow;
    count_ = std::min(count_ + 1, kWindow);
    if (count_ < kWindow)
    {
      return false;
    }

    Vector mean{};
    for (std::size_t axis = 0; axis < mean.size(); ++axis)
    {
      double low = window_[0][axis], high = low, sum = 0.0;
      for (const auto & sample : window_)
      {
        low = std::min(low, sample[axis]);
        high = std::max(high, sample[axis]);
        sum += sample[axis];
      }
      if (high - low > kMaxSpread)
      {
        return false;
      }
      mean[axis] = sum / kWindow;
    }
    bias_ = mean;
    valid_ = true;
    return true;
  }

  /// Zero until the first estimate.
  const Vector & bias() const { return bias_; }
  bool valid() const { return valid_; }

private:
  std::array<Vector, kWindow> window_{};
  std::size_t count_ = 0;
  std::size_t next_ = 0;
  Vector bias_{};
  bool valid_ = false;
};

}  // namespace minihema_launch

#endif  // MINIHEMA_LAUNCH__GYRO_BIAS_ESTIMATOR_HPP_

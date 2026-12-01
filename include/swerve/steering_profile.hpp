#pragma once
// Pod steering motion: pod-space error -> a profiled pod RATE.
//
// Steering is position-controlled, so the target motion is constrained BEFORE
// it reaches the motor (Doc 1 section 10.3):
//   * proportional pull toward the target, capped at a max pod rate
//   * a braking limit sqrt(2 * accel * |error|) so the pod slows down in time
//     instead of overshooting
//   * the rate itself changes no faster than the max pod acceleration
//
// The profiled rate is what gets sent to the steering motor (as a velocity)
// AND what the drive-compensation uses as its low-lag "requested pod rate"
// (Doc 2 section 8.2). It is in canonical pod units: rad/s, positive = clockwise.

#include <cmath>

#include "swerve/angle_math.hpp"

namespace swerve {

struct SteeringProfileParams {
	double kpPerSec;              // pod rate (rad/s) per rad of error
	double maxRateRadPerSec;
	double maxAccelRadPerSec2;
	double settleToleranceRad;    // below this error the pod is "there"
};

class SteeringProfile {
public:
	explicit SteeringProfile(const SteeringProfileParams& params) : p_(params) {}

	void reset() { rateRadPerSec_ = 0.0; }

	// errorRad: wrapped shortest error (target - measured). Returns the new
	// profiled pod rate in rad/s.
	double update(const double errorRad, const double dt) {
		double desired = clampValue(p_.kpPerSec * errorRad, -p_.maxRateRadPerSec, p_.maxRateRadPerSec);
		const double brakingLimit = std::sqrt(2.0 * p_.maxAccelRadPerSec2 * std::abs(errorRad));
		desired = clampValue(desired, -brakingLimit, brakingLimit);
		if (std::abs(errorRad) < p_.settleToleranceRad) desired = 0.0;

		const double maxStep = p_.maxAccelRadPerSec2 * dt;
		rateRadPerSec_ += clampValue(desired - rateRadPerSec_, -maxStep, maxStep);
		return rateRadPerSec_;
	}

private:
	SteeringProfileParams p_;
	double rateRadPerSec_ = 0.0;
};

}  // namespace swerve

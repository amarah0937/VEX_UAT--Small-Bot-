#pragma once
// Per-module target selection: low-speed angle hold + direct/flipped
// optimization with hysteresis (Doc 1 sections 8.1-8.3).
//
// A ground vector can be made two ways: pod at angle A with the wheel forward,
// or pod at A + 180 degrees with the wheel BACKWARD. Choosing the one that
// needs less pod travel means forward <-> backward never turns the pod.
//
// This stage OWNS the sign of the wheel speed. It returns a signed physical
// wheel speed (negative when flipped). Nothing downstream may apply the flip
// again (guide conflict C2).

#include <cmath>

#include "swerve/angle_math.hpp"
#include "swerve/types.hpp"

namespace swerve {

struct OptimizerParams {
	double holdEnterMps;     // below this requested speed, hold the angle
	double holdExitMps;      // above this, resume (exit > enter = hysteresis)
	double flipEnterRad;     // direct travel above this -> switch to flipped
	double flipExitRad;      // direct travel below this -> back to direct
};

class ModuleOptimizer {
public:
	explicit ModuleOptimizer(const OptimizerParams& params) : p_(params) {}

	void reset() { initialized_ = false; }

	// measuredPodRad is the wrapped, measured pod angle.
	ModuleState update(const ModuleRequest& request, const double measuredPodRad) {
		if (!initialized_) {
			// First cycle after (re)homing: hold wherever the pod points.
			lastTargetRad_ = measuredPodRad;
			held_ = true;
			flipped_ = false;
			initialized_ = true;
		}

		// ---- low-speed angle hold (enter/exit thresholds)
		if (held_) {
			if (request.speedMps > p_.holdExitMps) held_ = false;
		} else {
			if (request.speedMps < p_.holdEnterMps) held_ = true;
		}
		if (held_) {
			// atan2 of a near-zero vector is noise: keep the last angle, stop
			// the wheel, and leave the flip state alone.
			return {0.0, lastTargetRad_, flipped_, true};
		}

		// ---- direct / flipped with hysteresis
		const double directAngle = wrapPi(request.angleRad);
		const double directTravel = std::abs(shortestError(directAngle, measuredPodRad));
		if (!flipped_) {
			if (directTravel > p_.flipEnterRad) flipped_ = true;
		} else {
			if (directTravel < p_.flipExitRad) flipped_ = false;
		}

		const double targetAngle = flipped_ ? wrapPi(directAngle + kPi) : directAngle;
		lastTargetRad_ = targetAngle;
		return {flipped_ ? -request.speedMps : request.speedMps, targetAngle, flipped_, false};
	}

	bool flipped() const { return flipped_; }
	bool held() const { return held_; }

private:
	OptimizerParams p_;
	bool initialized_ = false;
	bool held_ = true;
	bool flipped_ = false;
	double lastTargetRad_ = 0.0;
};

}  // namespace swerve

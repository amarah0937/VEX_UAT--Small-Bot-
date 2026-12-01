#pragma once
// Controller conditioning: raw stick counts -> one synchronized ChassisCommand.
//
// Doc 1 sections 6.2-6.5:
//   * normalize once at the boundary
//   * RADIAL deadband on the translation vector (not per axis), so diagonals
//     are not distorted
//   * one blended linear/cubic response curve on the magnitude
//   * translation limited as magnitude + direction (never independent X/Y
//     filters, which invent directions the driver never asked for)
//   * a big direction reversal slows to ~0 first, turns, then speeds up
//   * rotation is slew limited separately
//
// Pure logic, no hardware access.

#include <cmath>

#include "swerve/angle_math.hpp"
#include "swerve/types.hpp"

namespace swerve {

struct InputParams {
	double translationDeadband;       // radial, normalized 0..1
	double rotationDeadband;          // normalized 0..1
	double linearWeight;              // response curve = linear*x + cubic*x^3
	double cubicWeight;
	double translationAccelPerSec;    // normalized units per second
	double translationDecelPerSec;
	double directionSlewRadPerSec;
	double rotationAccelPerSec;
	double rotationDecelPerSec;
	double maxTranslationMps;         // full stick = this ground speed
	double maxOmegaRadPerSec;         // full stick = this spin rate
	double rotationSign;              // +1 = stick right spins clockwise
};

// Raw controller counts, -127..127. forward: stick up is positive.
struct RawInput {
	int forward = 0;
	int strafe = 0;
	int rotate = 0;
};

class InputConditioner {
public:
	explicit InputConditioner(const InputParams& params) : p_(params) {}

	void reset() {
		magnitude_ = 0.0;
		directionRad_ = 0.0;
		omega_ = 0.0;
	}

	// dt must be the measured, clamped control period in seconds.
	ChassisCommand update(const RawInput& raw, double dt) {
		// ---- normalize once, at the boundary
		const double strafe = clampValue(raw.strafe / 127.0, -1.0, 1.0);
		const double forward = clampValue(raw.forward / 127.0, -1.0, 1.0);
		const double rotate = clampValue(raw.rotate / 127.0, -1.0, 1.0);

		// ---- translation: polar, radial deadband, response curve
		const double rawMagnitude = std::hypot(strafe, forward);
		const double targetMagnitude = shape(radialDeadband(rawMagnitude, p_.translationDeadband));
		const double targetDirection = std::atan2(strafe, forward);

		// ---- rotation target
		const double rotationMagnitude =
			shape(radialDeadband(std::abs(rotate), p_.rotationDeadband));
		const double targetOmega = std::copysign(rotationMagnitude, rotate);

		slewTranslation(targetMagnitude, targetDirection, dt);
		slewRotation(targetOmega, dt);

		ChassisCommand out;
		out.vxMps = magnitude_ * std::sin(directionRad_) * p_.maxTranslationMps;
		out.vyMps = magnitude_ * std::cos(directionRad_) * p_.maxTranslationMps;
		out.omegaRadPerSec = omega_ * p_.maxOmegaRadPerSec * p_.rotationSign;
		return out;
	}

	double translationMagnitude() const { return magnitude_; }  // normalized; used by the tests

private:
	// Below this magnitude the current direction is meaningless, so a new
	// direction is simply adopted instead of being slewed toward.
	static constexpr double kDirectionAdoptMagnitude = 0.02;
	// A direction change bigger than this makes the robot slow down first.
	static constexpr double kReversalAngleRad = kPi / 2.0;

	static double radialDeadband(double magnitude, double deadband) {
		if (magnitude <= deadband) return 0.0;
		return clampValue((magnitude - deadband) / (1.0 - deadband), 0.0, 1.0);
	}

	double shape(double x) const {
		const double total = p_.linearWeight + p_.cubicWeight;
		return (p_.linearWeight * x + p_.cubicWeight * x * x * x) / total;
	}

	void slewTranslation(double targetMagnitude, double targetDirection, double dt) {
		double effectiveTarget = targetMagnitude;

		if (magnitude_ <= kDirectionAdoptMagnitude) {
			// Essentially stopped: take the requested direction immediately.
			if (targetMagnitude > 0.0) directionRad_ = targetDirection;
		} else if (targetMagnitude > 0.0) {
			const double error = shortestError(targetDirection, directionRad_);
			if (std::abs(error) > kReversalAngleRad) {
				// Big turn-around: slow down to (almost) a stop on the OLD
				// direction, adopt the new one there, then speed up. Rotating
				// the direction while still moving fast would sweep the robot
				// through sideways headings the driver never asked for.
				effectiveTarget = 0.0;
			} else {
				const double step = p_.directionSlewRadPerSec * dt;
				directionRad_ = wrapPi(directionRad_ + clampValue(error, -step, step));
			}
		}
		// If the stick is released the last direction is kept while slowing.

		const double delta = effectiveTarget - magnitude_;
		const double rate =
			delta > 0.0 ? p_.translationAccelPerSec : p_.translationDecelPerSec;
		const double maxStep = rate * dt;
		magnitude_ = clampValue(magnitude_ + clampValue(delta, -maxStep, maxStep), 0.0, 1.0);
	}

	void slewRotation(double targetOmega, double dt) {
		double target = targetOmega;
		// A sign reversal passes through zero first.
		if (omega_ * target < 0.0) target = 0.0;
		const bool speedingUp = std::abs(target) > std::abs(omega_);
		const double rate = speedingUp ? p_.rotationAccelPerSec : p_.rotationDecelPerSec;
		const double maxStep = rate * dt;
		omega_ = clampValue(omega_ + clampValue(target - omega_, -maxStep, maxStep), -1.0, 1.0);
	}

	InputParams p_;
	double magnitude_ = 0.0;
	double directionRad_ = 0.0;
	double omega_ = 0.0;
};

}  // namespace swerve

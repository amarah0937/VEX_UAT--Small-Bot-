#pragma once
// Drive-motor setpoint = base wheel term + pod-coupling cancellation term.
//
// WHY: turning the pod backdrives the wheel through the gear train, so the
// wheel rolls even when the drive motor is stopped. The cure is to also spin
// the drive motor at the right rate while the pod turns.
//
// SIZE OF THE CANCELLATION. Two quantities are MEASURED on the robot (see
// config.hpp), not derived from tooth counts (the tooth counts in the design
// docs did not match the real robot):
//
//     induced wheel revs per pod rev   (drive motor held still, pod turned by hand)
//     drive motor revs per wheel rev   (pod locked, drive motor turned)
//
// Taking back the induced wheel motion needs
//
//     cancellation = induced * motorRevPerWheelRev     (motor revs per pod rev)
//
// The wheel rolls according to its speed RELATIVE TO THE POD, which is why this
// is a pure feedforward on the pod's rate and is independent of where the wheel
// is pointing or whether the module is flipped.
//
// ORDER (guide C3 / rules R3-R4): cosine alignment scaling is applied to the
// INTENDED wheel speed only. The cancellation is added afterwards, unscaled, so
// it stays active whenever the pod is turning, even at zero wheel speed.
//
// SIGN: couplingSign = +1 means "a clockwise pod rotation drags the wheel
// FORWARD" (what the old drivetrain measured). The cancellation is then
// -couplingSign * cancel * podRpm. Bench-verify per module.
//
// SATURATION (guide C9): compensation has priority. The base term is squeezed
// into whatever authority is left, and what was lost is reported separately.
// Speed limits elsewhere reserve headroom so this rarely triggers.

#include <cmath>

#include "swerve/angle_math.hpp"

namespace swerve {

struct DriveCompParams {
	double motorRpmPerWheelMps;        // base conversion, includes the drive ratio
	double cancelMotorRevPerPodRev;    // 1.0 for this mechanism
	double couplingSign;               // +1 / -1 per module, bench validated
	double requestedRateWeight;        // blend: requested vs measured pod rate
	double podRateDeadbandRadPerSec;   // ignore smaller effective pod rates
	double driveLimitRpm;              // drive authority (cartridge based)
};

struct DriveSetpoint {
	double baseRpm = 0.0;
	double couplingRpm = 0.0;
	double finalRpm = 0.0;
	double lostBaseRpm = 0.0;
	double lostCouplingRpm = 0.0;
	double effectivePodRateRadPerSec = 0.0;
	bool saturated = false;
};

// Cosine alignment: full speed when the pod points at its target, zero at 90
// degrees off, never negative (a flipped module is at most ~100 degrees off).
inline double alignmentScale(const double steeringErrorRad) {
	return std::fmax(0.0, std::cos(steeringErrorRad));
}

// alignedWheelMps: SIGNED physical wheel speed AFTER the optimizer flip and
//                  AFTER cosine scaling.
// requestedPodRate / actualPodRate: canonical pod rad/s, + = clockwise.
inline DriveSetpoint calculateDriveSetpoint(const double alignedWheelMps,
											const double requestedPodRate,
											const double actualPodRate,
											const DriveCompParams& p) {
	DriveSetpoint out;

	out.baseRpm = alignedWheelMps * p.motorRpmPerWheelMps;

	double effective = p.requestedRateWeight * requestedPodRate +
					   (1.0 - p.requestedRateWeight) * actualPodRate;
	if (std::abs(effective) < p.podRateDeadbandRadPerSec) effective = 0.0;
	out.effectivePodRateRadPerSec = effective;

	out.couplingRpm = -p.couplingSign * p.cancelMotorRevPerPodRev * radPerSecToRpm(effective);

	const double limit = p.driveLimitRpm;
	const double couplingApplied = clampValue(out.couplingRpm, -limit, limit);
	// Keep base + coupling inside +-limit, coupling first.
	const double baseApplied =
		clampValue(out.baseRpm, -limit - couplingApplied, limit - couplingApplied);

	out.finalRpm = baseApplied + couplingApplied;
	out.lostBaseRpm = out.baseRpm - baseApplied;
	out.lostCouplingRpm = out.couplingRpm - couplingApplied;
	out.saturated = std::abs(out.lostBaseRpm) > 1e-9 || std::abs(out.lostCouplingRpm) > 1e-9;
	return out;
}

}  // namespace swerve

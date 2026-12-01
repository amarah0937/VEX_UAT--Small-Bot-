#pragma once
// One module's complete control step, with NO hardware access.
//
//   request -> optimizer (hold / flip) -> pod error -> steering profile
//           -> cosine alignment -> drive setpoint (base + coupling) -> motor RPMs
//
// SwerveModule (hardware) feeds it measurements and applies the two outputs, so
// everything here can be unit tested and simulated on a desktop.

#include "swerve/angle_math.hpp"
#include "swerve/drive_compensation.hpp"
#include "swerve/module_optimizer.hpp"
#include "swerve/steering_profile.hpp"
#include "swerve/types.hpp"

namespace swerve {

struct ModuleControllerParams {
	OptimizerParams optimizer;
	SteeringProfileParams steering;
	DriveCompParams drive;
	double steerMotorRevPerPodRev;    // 2.0
	double steerNominalRpm;           // steering cartridge limit
	double actualRateFilterTauSec;    // light low-pass on the measured pod rate
};

struct ModuleOutput {
	double driveMotorRpm = 0.0;  // canonical: positive = wheel physically forward
	double steerMotorRpm = 0.0;  // canonical: positive = pod clockwise
	ModuleTelemetry telemetry;
};

class ModuleController {
public:
	explicit ModuleController(const ModuleControllerParams& params)
		: p_(params), optimizer_(params.optimizer), profile_(params.steering) {}

	void reset() {
		optimizer_.reset();
		profile_.reset();
		primed_ = false;
		actualPodRate_ = 0.0;
	}

	// podContinuousRad: pod angle from the steering encoder (may exceed +-pi).
	// measuredPodRate:  pod rate from the steering encoder, rad/s, + = clockwise.
	ModuleOutput step(const ModuleRequest& request, const double podContinuousRad,
					  const double measuredPodRate, const double dt) {
		const double podWrapped = wrapPi(podContinuousRad);

		const ModuleState state = optimizer_.update(request, podWrapped);

		const double errorRad = shortestError(state.angleRad, podWrapped);
		const double requestedPodRate = profile_.update(errorRad, dt);

		// Light low-pass on the measured rate (Doc 2: avoid heavy lag).
		if (!primed_) {
			actualPodRate_ = measuredPodRate;
			primed_ = true;
		} else {
			const double alpha = dt / (p_.actualRateFilterTauSec + dt);
			actualPodRate_ += alpha * (measuredPodRate - actualPodRate_);
		}

		const double align = alignmentScale(errorRad);
		const DriveSetpoint drive = calculateDriveSetpoint(
			state.signedSpeedMps * align, requestedPodRate, actualPodRate_, p_.drive);

		ModuleOutput out;
		out.driveMotorRpm = drive.finalRpm;
		out.steerMotorRpm = clampValue(
			radPerSecToRpm(requestedPodRate) * p_.steerMotorRevPerPodRev,
			-p_.steerNominalRpm, p_.steerNominalRpm);

		ModuleTelemetry& t = out.telemetry;
		t.targetDeg = compassDegrees(state.angleRad);
		t.podDeg = compassDegrees(podWrapped);
		t.errorDeg = radToDeg(errorRad);
		t.alignScale = align;
		t.requestedPodRpm = radPerSecToRpm(requestedPodRate);
		t.actualPodRpm = radPerSecToRpm(actualPodRate_);
		t.baseDriveRpm = drive.baseRpm;
		t.couplingDriveRpm = drive.couplingRpm;
		t.finalDriveRpm = drive.finalRpm;
		t.steerMotorRpm = out.steerMotorRpm;
		t.lostBaseRpm = drive.lostBaseRpm;
		t.lostCouplingRpm = drive.lostCouplingRpm;
		t.flipped = state.flipped;
		t.held = state.held;
		t.saturated = drive.saturated;
		return out;
	}

private:
	ModuleControllerParams p_;
	ModuleOptimizer optimizer_;
	SteeringProfile profile_;
	bool primed_ = false;
	double actualPodRate_ = 0.0;
};

}  // namespace swerve

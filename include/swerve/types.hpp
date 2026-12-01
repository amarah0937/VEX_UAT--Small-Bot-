#pragma once
// Plain data types passed between the stages of the control pipeline.
// Every field name carries its unit (Mps, Rad, RadPerSec, Rpm, Sec, Deg).

namespace swerve {

// Where a module sits relative to the robot center.
struct Vec2 {
	double xM = 0.0;  // +x = right
	double yM = 0.0;  // +y = forward
};

// What the driver is asking the whole robot to do (after input conditioning).
struct ChassisCommand {
	double vxMps = 0.0;          // strafe,  +x = right
	double vyMps = 0.0;          // forward, +y = forward
	double omegaRadPerSec = 0.0; // spin, positive = clockwise
};

// What the kinematics ask of one module (before optimization).
struct ModuleRequest {
	double speedMps = 0.0;  // ground speed magnitude, always >= 0
	double angleRad = 0.0;  // direction of travel, compass convention
};

// What one module should actually do after optimization.
struct ModuleState {
	double signedSpeedMps = 0.0;  // NEGATIVE when the module runs flipped
	double angleRad = 0.0;        // pod target, wrapped to [-pi, pi)
	bool flipped = false;         // per-module direct/flipped state
	bool held = true;             // low-speed angle hold active
};

// One module's diagnostics for one control cycle.
struct ModuleTelemetry {
	double targetDeg = 0.0;      // pod target, compass degrees
	double podDeg = 0.0;         // measured pod angle, compass degrees
	double errorDeg = 0.0;       // wrapped steering error
	double alignScale = 0.0;     // cosine alignment scale applied to wheel speed
	double requestedPodRpm = 0.0;
	double actualPodRpm = 0.0;   // filtered
	double baseDriveRpm = 0.0;
	double couplingDriveRpm = 0.0;
	double finalDriveRpm = 0.0;
	double steerMotorRpm = 0.0;
	double lostBaseRpm = 0.0;
	double lostCouplingRpm = 0.0;
	bool flipped = false;
	bool held = true;
	bool saturated = false;
	bool sensorValid = true;
};

}  // namespace swerve

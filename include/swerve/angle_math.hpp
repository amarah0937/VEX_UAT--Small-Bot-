#pragma once
// Angle and unit helpers shared by the whole drivetrain.
//
// Project-wide angle convention (compass style):
//   0 rad  = pointing straight forward (+y)
//   +angle = clockwise, toward +x (right)
// This is what atan2(x, y) returns, and it is what every module, target and
// telemetry value in this project uses.
//
// Pure functions only. No hardware access, so it runs on a desktop too.

#include <cmath>

namespace swerve {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

constexpr double degToRad(double deg) { return deg * kPi / 180.0; }
constexpr double radToDeg(double rad) { return rad * 180.0 / kPi; }
constexpr double rpmToRadPerSec(double rpm) { return rpm * kTwoPi / 60.0; }
constexpr double radPerSecToRpm(double radPerSec) { return radPerSec * 60.0 / kTwoPi; }

constexpr double clampValue(double v, double lo, double hi) {
	return v < lo ? lo : (v > hi ? hi : v);
}

// Wraps an angle into [-pi, pi). A non-finite input (a PROS motor that is
// unplugged reports +infinity) returns 0 instead of looping or propagating NaN.
inline double wrapPi(double angle) {
	if (!std::isfinite(angle)) return 0.0;
	angle = std::fmod(angle + kPi, kTwoPi);
	if (angle < 0.0) angle += kTwoPi;
	return angle - kPi;
}

// Signed shortest rotation that takes `measured` to `target`, in (-pi, pi].
inline double shortestError(double target, double measured) {
	return wrapPi(target - measured);
}

// Compass-style heading in [0, 360) degrees (telemetry only).
inline double compassDegrees(double angleRad) {
	double deg = radToDeg(wrapPi(angleRad));
	if (deg < 0.0) deg += 360.0;
	return deg;
}

}  // namespace swerve

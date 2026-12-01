#pragma once
// Four-module inverse kinematics plus ONE global speed normalization.
//
// Frame: +x = right, +y = forward, omega positive = clockwise (seen from above).
// A point at (x, y) on a body spinning clockwise at omega moves with
//     (vx, vy) = (+omega * y, -omega * x)
// e.g. the front-left module (x<0, y>0) is pushed forward-right, 45 degrees.
//
// Doc 1 section 7.3: if any module is asked for more than the allowed speed,
// ALL modules are scaled by the same factor so the requested translation /
// rotation ratio is preserved. Never clamp modules independently.

#include <algorithm>
#include <array>
#include <cmath>

#include "swerve/angle_math.hpp"
#include "swerve/types.hpp"

namespace swerve {

constexpr std::size_t kNumModules = 4;

struct KinematicsResult {
	std::array<ModuleRequest, kNumModules> modules{};
	double largestRawMps = 0.0;  // before normalization
	double scale = 1.0;          // common factor applied to every module (<= 1)
};

inline KinematicsResult inverseKinematics(const ChassisCommand& command,
										  const std::array<Vec2, kNumModules>& positions,
										  const double maxWheelSpeedMps) {
	KinematicsResult result;

	for (std::size_t i = 0; i < kNumModules; ++i) {
		const double moduleVx = command.vxMps + command.omegaRadPerSec * positions[i].yM;
		const double moduleVy = command.vyMps - command.omegaRadPerSec * positions[i].xM;
		result.modules[i].speedMps = std::hypot(moduleVx, moduleVy);
		result.modules[i].angleRad = std::atan2(moduleVx, moduleVy);
		result.largestRawMps = std::max(result.largestRawMps, result.modules[i].speedMps);
	}

	if (result.largestRawMps > maxWheelSpeedMps && result.largestRawMps > 0.0) {
		result.scale = maxWheelSpeedMps / result.largestRawMps;
		for (auto& m : result.modules) m.speedMps *= result.scale;
	}
	return result;
}

}  // namespace swerve

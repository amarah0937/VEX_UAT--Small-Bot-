#pragma once
// The one owner of all eight motors.
//
// periodic() runs one complete, synchronized control cycle:
//   one controller snapshot -> one ChassisCommand -> four module requests ->
//   four module computations -> ONE output commit.
// Nothing else may command these motors.

#include <array>
#include <memory>

#include "main.h"

#include "swerve/config.hpp"
#include "swerve/input_conditioner.hpp"
#include "swerve/kinematics.hpp"
#include "swerve/swerve_module.hpp"
#include "swerve/types.hpp"

namespace swerve {

// Snapshot for the display task. It is written by the control loop and read by
// a lower-priority task; a torn read only ever garbles one display refresh.
struct DriveTelemetry {
	bool homed = false;
	bool sensorsOk = true;
	ChassisCommand command;
	double normalizationScale = 1.0;
	double dtSec = 0.0;
	std::array<ModuleTelemetry, kNumModules> modules{};
};

class SwerveDrive {
public:
	SwerveDrive();

	void configure();            // brake modes, stop everything
	bool homeSteering();         // tare all four steering encoders (pods must be centered)

	// Driver control: raw sticks -> conditioning -> drive. Returns false if the
	// drive was inhibited (not homed or a sensor is invalid).
	bool periodic(const RawInput& raw, double dt);

	// Direct chassis command (autonomous). Skips driver conditioning.
	bool driveChassis(const ChassisCommand& command, double dt);

	void stop();

	SwerveModule& module(std::size_t i) { return modules_[i]; }
	DriveTelemetry snapshot() const { return telemetry_; }

private:
	bool runCycle(const ChassisCommand& command, double dt);

	std::array<SwerveModule, kNumModules> modules_;
	std::array<Vec2, kNumModules> positions_;
	InputConditioner conditioner_;
	bool homed_ = false;
	DriveTelemetry telemetry_;
};

}  // namespace swerve

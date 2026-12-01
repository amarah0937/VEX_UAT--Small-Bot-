#pragma once
// Hardware adapter for ONE module: two V5 motors + the pure ModuleController.
//
// This is the only place (besides SwerveDrive) that touches motors. It
//   * configures the motors from ModuleConfig (reversal is applied here, once,
//     by PROS - nothing upstream multiplies by an install sign),
//   * reads the steering encoder ONCE per cycle and converts motor -> pod
//     coordinates (2:1),
//   * runs the pure controller,
//   * applies the two motor commands only when commit() is called.

#include "main.h"

#include "swerve/config.hpp"
#include "swerve/module_controller.hpp"
#include "swerve/types.hpp"

namespace swerve {

class SwerveModule {
public:
	explicit SwerveModule(const ModuleConfig& config);

	void configureMotors();           // brake modes
	bool tareSteering();              // call with the pod centered; false on failure
	bool sample();                    // read steering sensors once; false if invalid
	void compute(const ModuleRequest& request, double dt);  // no motor output yet
	void commit();                    // send both motor commands
	void stop();                      // zero both motors immediately
	void resetController();           // forget optimizer/profile state (after homing)

	double drivePowerWatts();         // telemetry only
	const ModuleTelemetry& telemetry() const { return telemetry_; }
	const char* name() const { return config_.name; }

private:
	ModuleConfig config_;
	pros::Motor drive_;
	pros::Motor steer_;
	ModuleController controller_;

	double podContinuousRad_ = 0.0;
	double podRateRadPerSec_ = 0.0;
	bool sensorValid_ = false;

	ModuleOutput output_;
	ModuleTelemetry telemetry_;
};

}  // namespace swerve

#pragma once
// Startup reference (Doc 1 section 9.3, "manual forward alignment"):
// the driver centers all four pods by hand, presses X, and the steering
// encoders are zeroed there. Driving stays inhibited until that has happened.

#include "main.h"

#include "swerve/swerve_drive.hpp"

namespace swerve {

// Blocks until X is pressed and the encoders are zeroed. Returns false (and
// leaves all motors stopped) if zeroing failed; the error stays on screen.
bool alignAndHome(pros::Controller& controller, SwerveDrive& drive);

}  // namespace swerve

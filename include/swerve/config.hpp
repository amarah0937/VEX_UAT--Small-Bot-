#pragma once
// Robot-specific numbers live in this file. The exception is loop timing and the
// autonomous test values, which are plain numbers in main.cpp. Units are in the name: M, Mps, Rad, Deg, Rpm, Sec.
//
// Geometry and wheel size are given in inches (how you measure them) and turned
// into meters once, here.

#include <array>
#include <cmath>
#include <cstdint>

#include "swerve/angle_math.hpp"
#include "swerve/drive_compensation.hpp"
#include "swerve/input_conditioner.hpp"
#include "swerve/kinematics.hpp"
#include "swerve/module_controller.hpp"
#include "swerve/module_optimizer.hpp"
#include "swerve/steering_profile.hpp"
#include "swerve/types.hpp"

namespace swerve {

enum class Cartridge { Red100, Green200, Blue600 };

constexpr double nominalRpm(const Cartridge c) {
	return c == Cartridge::Red100 ? 100.0 : (c == Cartridge::Green200 ? 200.0 : 600.0);
}

struct ModuleConfig {
	const char* name;
	std::int8_t drivePort;
	std::int8_t steerPort;
	bool driveReversed;   // applied ONCE, by PROS (negative port). Never multiplied again.
	bool steerReversed;   // makes positive steer motor motion = clockwise pod
	Vec2 position;
	double couplingSign;  // +1: clockwise pod turn drags the wheel forward. Bench-verify.
};

namespace config {

// ------------------------------------------------------------------ geometry
inline constexpr double kInchToM = 0.0254;
inline constexpr double kWheelbaseM = 10.5 * kInchToM;   // front-to-back between pods
inline constexpr double kTrackwidthM = 10.5 * kInchToM;  // left-to-right between pods
inline constexpr double kHalfLengthM = kWheelbaseM / 2.0;
inline constexpr double kHalfWidthM = kTrackwidthM / 2.0;

inline constexpr Vec2 kPosFrontLeft{-kHalfWidthM, +kHalfLengthM};
inline constexpr Vec2 kPosRearLeft{-kHalfWidthM, -kHalfLengthM};
inline constexpr Vec2 kPosFrontRight{+kHalfWidthM, +kHalfLengthM};
inline constexpr Vec2 kPosRearRight{+kHalfWidthM, -kHalfLengthM};

// ---------------------------------------------------------------- mechanics
inline constexpr Cartridge kDriveCartridge = Cartridge::Green200;
inline constexpr Cartridge kSteerCartridge = Cartridge::Green200;

inline constexpr double kWheelDiameterM = 3.25 * kInchToM;  // measure a rollout when you can
inline constexpr double kWheelCircumferenceM = kPi * kWheelDiameterM;

// Drive train, as each stage's driver -> driven teeth. These are the values you
// set after the first 1 m test (the original 2.0 drove 2 m). With them the
// product below is 24/36 * 48/36 = 0.889 motor revolutions per wheel revolution.
// Always confirm with the 1 m autonomous test: new ratio = old ratio x (1.0 m /
// distance driven). (The 2 m result on its own pointed at 1.0.)
inline constexpr double kDriveStage1DriverTeeth = 36.0;
inline constexpr double kDriveStage1DrivenTeeth = 24.0;
inline constexpr double kDriveStage2DriverTeeth = 36.0;
inline constexpr double kDriveStage2DrivenTeeth = 48.0;
inline constexpr double kDriveMotorRevPerWheelRev =
	(kDriveStage1DrivenTeeth / kDriveStage1DriverTeeth) *
	(kDriveStage2DrivenTeeth / kDriveStage2DriverTeeth);

// 40T motor gear driving an 80T pod gear.
inline constexpr double kSteerMotorRevPerPodRev = 2.0;

// Pod rotation backdrives the wheel. MEASURE this one too:
//   hold the drive motor still, turn the pod exactly one revolution by hand,
//   count how many revolutions the wheel makes.
// 0.5 is the value written in the v1 config ("a clockwise pod revolution turns
// its wheel forward by half a revolution"). VERIFY it on this robot.
inline constexpr double kInducedWheelRevPerPodRev = 0.5;

// The drive motor must turn enough to take back that wheel motion. The robot
// code reads ONLY this product: it sets the size of the
// cancellation term (config -> DriveCompParams.cancelMotorRevPerPodRev).
//   cancellation = induced wheel revs per pod rev * motor revs per wheel rev
inline constexpr double kCancelMotorRevPerPodRev =
	kInducedWheelRevPerPodRev * kDriveMotorRevPerWheelRev;  // about 0.44 with the current teeth

// Drive motor RPM that gives 1 m/s at the wheel (pod locked).
inline constexpr double kMotorRpmPerWheelMps =
	60.0 * kDriveMotorRevPerWheelRev / kWheelCircumferenceM;

// ----------------------------------------------------------- steering motion
inline constexpr double kPodMaxRateDegPerSec = 240.0;
inline constexpr double kPodMaxAccelDegPerSec2 = 1500.0;
inline constexpr double kPodRateKpPerSec = 10.0;       // pod rad/s per rad of error. Tune.
inline constexpr double kPodSettleToleranceDeg = 0.5;

inline constexpr double kPodMaxRateRadPerSec = degToRad(kPodMaxRateDegPerSec);
static_assert(radPerSecToRpm(kPodMaxRateRadPerSec) * kSteerMotorRevPerPodRev <=
				  nominalRpm(kSteerCartridge),
			  "Pod max rate needs more steering motor RPM than the cartridge can give.");

// -------------------------------------------------------------- drive limits
// Drive authority is split: some of it is RESERVED so the pod can turn at full
// rate while the wheel is also being commanded. The reserve is exactly the
// cancellation RPM needed at the fastest pod rate (plus a margin).
inline constexpr double kDriveUsableFraction = 1.0;  // <1.0 leaves margin for load/sag
inline constexpr double kDriveLimitRpm = nominalRpm(kDriveCartridge) * kDriveUsableFraction;
inline constexpr double kReserveMargin = 1.1;
inline constexpr double kCompensationReserveRpm = radPerSecToRpm(kPodMaxRateRadPerSec) * kCancelMotorRevPerPodRev * kReserveMargin;
inline constexpr double kBaseDriveLimitRpm = kDriveLimitRpm - kCompensationReserveRpm;
static_assert(kBaseDriveLimitRpm > 0.0, "Compensation reserve eats all drive authority.");

// Fastest wheel ground speed the chassis may ask for.
inline constexpr double kMaxWheelSpeedMps = kBaseDriveLimitRpm / kMotorRpmPerWheelMps;

inline const double kModuleRadiusM = std::sqrt(kHalfWidthM * kHalfWidthM + kHalfLengthM * kHalfLengthM);
// How much of the wheel budget pure rotation may use (1.0 = full stick spin
// uses every module's full wheel speed).
inline constexpr double kRotationAuthority = 1.0;

// ------------------------------------------------------------- driver input
inline constexpr double kTranslationDeadband = 0.08;  // radial
inline constexpr double kRotationDeadband = 0.10;
inline constexpr double kCurveLinearWeight = 0.35;
inline constexpr double kCurveCubicWeight = 0.65;
inline constexpr double kTranslationAccelPerSec = 3.0;
inline constexpr double kTranslationDecelPerSec = 5.5;
inline constexpr double kDirectionSlewDegPerSec = 540.0;
inline constexpr double kRotationAccelPerSec = 4.0;
inline constexpr double kRotationDecelPerSec = 6.0;
// +1: stick right = clockwise. If, after the bring-up checklist, the robot
// spins the wrong way while the pods form the right pinwheel, the module
// positions above are mirrored; fix those, not this.
inline constexpr double kRotationSign = +1.0;

inline InputParams makeInputParams() {
	return InputParams{kTranslationDeadband,
					   kRotationDeadband,
					   kCurveLinearWeight,
					   kCurveCubicWeight,
					   kTranslationAccelPerSec,
					   kTranslationDecelPerSec,
					   degToRad(kDirectionSlewDegPerSec),
					   kRotationAccelPerSec,
					   kRotationDecelPerSec,
					   kMaxWheelSpeedMps,
					   kRotationAuthority * kMaxWheelSpeedMps / kModuleRadiusM,
					   kRotationSign};
}

// ------------------------------------------------------- module optimization
inline constexpr double kHoldEnterFraction = 0.04;  // of kMaxWheelSpeedMps
inline constexpr double kHoldExitFraction = 0.07;
inline constexpr double kFlipEnterDeg = 100.0;
inline constexpr double kFlipExitDeg = 80.0;

// --------------------------------------------------------- coupling blending
inline constexpr double kRequestedRateWeight = 0.5;     // 1 = trust profile, 0 = trust encoder
inline constexpr double kActualRateFilterTauSec = 0.03;
inline constexpr double kPodRateDeadbandDegPerSec = 2.0;

// ------------------------------------------------------------------ modules
// Names are PHYSICAL corners (what the screens print). The first v2 drive test
// made the pods point at each other instead of forming a pinwheel, and v1's two
// rotation flags were equivalent to mirroring left/right, so the port groups are
// assigned to the opposite sides from v1's labels: ports 11/12 and 16/17 (drive
// reversed) are on the LEFT, ports 1/2 and 6/7 on the RIGHT. If the spin pinwheel
// check (README step 5) is still wrong, this table is the place to look.
//                                              name drive steer driveRev steerRev position            couplingSign
inline constexpr ModuleConfig kFL{"FL", 11, 12, true, true, kPosFrontLeft, +1.0};
inline constexpr ModuleConfig kRL{"RL", 16, 17, true, true, kPosRearLeft, +1.0};
inline constexpr ModuleConfig kFR{"FR", 1, 2, true, true, kPosFrontRight, +1.0};
inline constexpr ModuleConfig kRR{"RR", 6, 7, true, true, kPosRearRight, +1.0};

// Storage / print order everywhere: FL, RL, FR, RR.
inline constexpr std::array<ModuleConfig, kNumModules> kModules{kFL, kRL, kFR, kRR};

inline ModuleControllerParams makeModuleControllerParams(const ModuleConfig& m) {
	ModuleControllerParams p{};
	p.optimizer = OptimizerParams{kHoldEnterFraction * kMaxWheelSpeedMps,
								  kHoldExitFraction * kMaxWheelSpeedMps,
								  degToRad(kFlipEnterDeg),
								  degToRad(kFlipExitDeg)};
	p.steering = SteeringProfileParams{kPodRateKpPerSec,
									   kPodMaxRateRadPerSec,
									   degToRad(kPodMaxAccelDegPerSec2),
									   degToRad(kPodSettleToleranceDeg)};
	p.drive = DriveCompParams{kMotorRpmPerWheelMps,
							  kCancelMotorRevPerPodRev,
							  m.couplingSign,
							  kRequestedRateWeight,
							  degToRad(kPodRateDeadbandDegPerSec),
							  kDriveLimitRpm};
	p.steerMotorRevPerPodRev = kSteerMotorRevPerPodRev;
	p.steerNominalRpm = nominalRpm(kSteerCartridge);
	p.actualRateFilterTauSec = kActualRateFilterTauSec;
	return p;
}

}  // namespace config
}  // namespace swerve

#pragma once
// Screens. NOTHING here is allowed to block the 10 ms control loop.
//
// Controller screen facts (these caused the v1 display bugs):
//   * 3 lines x 15 characters
//   * it only accepts a text update about every 50 ms; faster ones are dropped
//   * so: print at most ONE line per ~60 ms, never delay between lines
//
// ControllerScreen owns that rule. DisplayTask is a low-priority task that
// shows motor power on the controller and a diagnostics page on the brain.

#include <cstdint>
#include <memory>

#include "main.h"

#include "swerve/swerve_drive.hpp"

namespace swerve {

class ControllerScreen {
public:
	static constexpr int kLines = 3;
	static constexpr int kWidth = 15;

	explicit ControllerScreen(pros::Controller& controller);

	// Store text for a line (truncated to 15 chars). Cheap, never prints.
	void set(int line, const char* text);
	// Call often (every 10-20 ms). Prints at most one changed/stale line, and only
	// if 60 ms have passed since the last print.
	void service();

private:
	struct Line {
		char text[kWidth + 1] = {0};
		bool dirty = false;
		std::uint32_t lastPrintMs = 0;
	};

	pros::Controller& controller_;
	Line lines_[kLines];
	std::uint32_t lastAnyPrintMs_ = 0;
	int next_ = 0;
};

// Brain-screen helper used by startup and the display task.
void brainPrint(int line, const char* text);

class DisplayTask {
public:
	DisplayTask(SwerveDrive& drive, pros::Controller& controller);
	// Safe to call more than once; only the first call creates the task.
	void start();
	// While paused the task prints nothing, so another piece of code (the
	// startup prompt) can own the screens.
	void setPaused(bool paused) { paused_ = paused; }

private:
	void loop();

	SwerveDrive& drive_;
	ControllerScreen screen_;
	std::unique_ptr<pros::Task> task_;
	volatile bool paused_ = false;
};

}  // namespace swerve

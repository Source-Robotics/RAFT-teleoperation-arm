// RAFT design constants: the same on every arm built to the CAD, so they live in the firmware and not in the
// per-arm settings in flash (config_store.h: encoder zeros, torque constants, ranges, spring, teleop settings).
// Plain C++11, no Arduino dependencies.
#pragma once

#include <stdint.h>

#include "kinematics.h"

namespace raft {

// Servo ticks against the model's + direction (PAR6's): how each servo sits in the arm. J1 and the trigger turn
// the other way round (first arm, 2026-11-02). These are the right-hand arm's; use jointDir() for the arm's hand.
constexpr int8_t kJointDir[kNumJoints] = {-1, 1, 1, 1, 1, 1, -1};

// The direction for an arm built for `hand` (kinematics.h): in the left-hand handle the trigger servo sits in the
// mirrored pocket, so it turns the other way round against the trigger; every other servo sits as in the right arm.
constexpr int kTriggerJoint = 6;
constexpr int8_t jointDir(int joint, Hand hand)
{
    return (joint == kTriggerJoint && hand == Hand::Left) ? (int8_t)-kJointDir[joint] : kJointDir[joint];
}

// The mechanical stop of every joint, as the angle the joint reads there (CAD convention: 0 in the standby pose).
// Measured on the first arm: how far each joint moves from its stop to standby (2026-11-02). J1's stop moved with the new
// base: 97.49 deg from the stop to standby in the CAD (docs/stops/J1_stop.png, 2026-12-01; it was -136.28), on the same
// side as before, clockwise seen from above (+J1 turns counterclockwise). The trigger's stop is the
// handle's face: its loop lies against the face at +0.4 deg in the CAD (a mesh sweep, 2026-12-01), and it opens toward
// negative angles. It was 39.63 until 2026-12-01, the face measured from the trigger standing upright (CAD -39.2 deg),
// which drew the captured trigger 39 deg inside the handle.
// A left-hand arm uses the same angles, not yet measured on one: its trigger and its stop are the mirror image of the
// right arm's, so the trigger angle at the stop is the same; J6's stop screw and the handle's tab against it lie in
// the mirror plane, and a CAD sweep of the mirrored handle gives J6 +-147.25 deg against the right arm's +-147.5 deg.
constexpr float kStopDeg[kNumJoints] = {-97.49f, -83.96f, 92.81f, -158.56f, 119.72f, 149.37f, 0.4f};

// Damping in Gravity mode, Nm s/rad: the servos' gears run so easily from the joint side that a light wrist joint keeps
// coasting after you let go. Tuned on the rebuilt arm with the J2 spring (2026-12-01); J2 and J4 stop by themselves.
constexpr float kGravityDampingNms[kNumJoints] = {0.015f, 0.0f, 0.08f, 0.0f, 0.04f, 0.03f, 0.055f};

// Hold, moves and replay use the servos' own position mode (stiff, full current), not a spring computed over the bus
// (soft: the bus delay makes more than about 2x shake). Gravity and teleoperation stay in current mode.
constexpr bool kHoldServoPosition = true;
constexpr int kPositionWrapMarginTicks = 64;   // position goals stay this far from the encoder's 0/4095 wrap

// The control loop, like PAR6's: 250 Hz. One tick needs about 3 ms of bus time (servo_bus.h), the rest is margin.
constexpr int kControlHz = 250;
constexpr uint32_t kControlPeriodUs = 1000000 / kControlHz;

}  // namespace raft

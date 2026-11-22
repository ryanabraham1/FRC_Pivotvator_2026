// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <string_view>

#include "subsystems/arm/ArmKinematics.h"

/**
 * Every arm pose the robot uses. Each was solved with arm::Solve from the field geometry
 * (FieldConstants.h) and the CAD geometry (ArmKinematics.h) for the robot standing where
 * ScoringTargets puts it: square to the target, bumpers kStandoff metres back from touching it.
 * ArmSetpointTest checks that each one still puts the coral or algae where it has to go, so change
 * them together with that test.
 */
namespace arm_setpoints {

struct Setpoint {
  std::string_view name;
  double pivotDeg;
  double extensionM;
  double wristDeg;
  /** Robot bumpers this far back from touching the reef / station / wall (m). */
  double standoffM;
  /** The coral leaves through the far end of the end effector (wheels pulling in), not the open
   * end: the back-side levels, where that end reaches back over the reef. */
  bool farEnd = false;

  arm::ArmState State() const { return {pivotDeg * arm::kDeg, extensionM, wristDeg * arm::kDeg}; }
};

/** The CAD pose: elevator flat on its hardstops, end effector in line with it. */
inline constexpr Setpoint kStow{"STOW", 0.0, 0.0, 0.0, 0.0};
/** Holding an algae: elevator down, mouth up, so the ball rides on top just over the bumper. */
inline constexpr Setpoint kStowAlgae{"STOW_ALGAE", 0.13, 0.003, 22.04, 0.0};

// Coral: the open end of the coral (where it leaves) just above and outside the branch tip, the
// coral pointing down the pipe, so the rollers push it straight onto the pipe.
/** L1: coral end over the trough, 0.62 m up, pointing 17 deg down. */
inline constexpr Setpoint kL1{"L1", 22.16, 0.021, 50.84, 0.20};
/** L2: coral 35 deg down, in line with the L2 pipe. */
inline constexpr Setpoint kL2{"L2", 42.02, 0.020, 12.98, 0.04};
/** L3: coral 35 deg down, in line with the L3 pipe. */
inline constexpr Setpoint kL3{"L3", 60.44, 0.263, -5.44, 0.0};
/** L4: coral 50 deg down, its end 1.5 cm over the post (elevator 8 mm from its soft limit). */
inline constexpr Setpoint kL4{"L4", 71.93, 0.800, -31.93, 0.0};

/**
 * L2-L4 over the back (the robot's back to the reef): the coral pushed out of the end effector's FAR
 * end, which reaches back over the branch. Solved against the real branch pipes (2025 field model)
 * with the elevator and end effector clear.
 * L4: the far end of the held coral sits above and just outside the post. The rollers feed
 * the coral onto the post after the chassis has stopped.
 * L3 drops the coral straight onto the pipe; L2, 16 cm off the reef, meets it 26 deg off its axis.
 */
inline constexpr Setpoint kL2Back{"L2_BACK", 109.0, 0.0, 42.0, 0.16, true};
inline constexpr Setpoint kL3Back{"L3_BACK", 93.0, 0.192, 32.0, 0.03, true};
inline constexpr Setpoint kL4Back{"L4_BACK", 96.75, 0.884, 38.25, 0.12, true};

/**
 * Coral station, loaded over the back (the robot's back to the station, 0.38 m off it): the open
 * end points up at the chute, on the axis of a coral riding out on the chute's floor (a coral
 * radius out from the bottom of the opening). Over the front the wrist would have to fold back
 * into the carriage. The end effector is 17.7 in behind the frame here (0.42 m off, as it used to
 * be, it was 19.3 in: over the extension limit).
 */
inline constexpr Setpoint kStation{"STATION", 131.84, 0.009, 60.16, 0.38};
/**
 * Coral on the carpet: elevator flat and all the way in, end effector hanging straight down, so a
 * coral lying in front of the robot (0.65 m ahead of its centre, pointing at it) passes between
 * the wheel stacks 7 cm off the carpet. The end effector's far end is then 18.05 in beyond the
 * frame by the CAD outline: the extension limit (arm::kMaxReachM), with nothing to spare, so the
 * elevator cannot be out at all in this pose.
 */
inline constexpr Setpoint kGroundCoral{"GROUND_CORAL", 0.0, 0.0, -90.0, 0.0};

/**
 * Staged coral ("mark") strike, autos: the ground pose with the end effector still cocked up
 * (15 deg nose-down), 15.3 in beyond the frame. Driving at a standing staged coral, the end
 * effector then swings down to the ground pose: its far corner comes down and forward onto the
 * coral's top and tips it over away from the robot, and the same swing leaves the end effector
 * down behind the lying coral's near end, so the robot just drives on, onto it (2910's
 * MARK_PUNCH, inside the extension limit: the elevator stays in).
 */
inline constexpr Setpoint kMarkPunch{"MARK_PUNCH", 0.0, 0.0, -15.0, 0.0};

// Algae: the ball's centre on the seat between the two flex-wheel rows (arm::AlgaeCenter), the
// mouth (arm::AlgaeMouthAngle) pointing at it, so the robot drives the wheels onto the ball and
// they pull it in. Solved with the CAD end effector's outline clear of the carpet and the ball clear
// of the elevator tubes.
/** Low reef algae: mouth level, ball 0.32 m beyond the bumper. */
inline constexpr Setpoint kAlgaeLow{"ALGAE_LOW", 55.05, 0.002, -133.37, 0.32};
/** High reef algae: mouth level, bumpers 8 cm off the reef (room to press the wheels in). */
inline constexpr Setpoint kAlgaeHigh{"ALGAE_HIGH", 80.36, 0.219, -158.19, 0.08};
/** Algae on the carpet: elevator flat and in, end effector hanging straight down (the coral
 * ground pose: the only one down there inside the extension limit), mouth forward 12 deg down at
 * the ball, 0.33 m beyond the bumper. The robot drives onto the ball; its seat is 1.6 cm lower
 * than a ball resting on the carpet sits, so the wheels take it a little high and it seats as the
 * arm lifts. */
inline constexpr Setpoint kAlgaeGround{"ALGAE_GROUND", 0.0, 0.0, -90.0, 0.0};
/** Algae on a staged coral (0.51 m up): mouth 12.5 deg down at the ball, 0.54 m beyond the
 * bumper, the end effector above the coral's top (and clear of the carpet and bumpers), so the
 * wheels take the algae without the robot shoving the coral over. Lined up with the right bumper
 * (ScoringTargets.h StagedAlgaePose). Solved like the others from the CAD end effector. */
inline constexpr Setpoint kAlgaeStaged{"ALGAE_STAGED", 24.73, 0.0, -115.06, 0.54};
/** Robot centre to the seated ball's centre in the staged-algae pose (m, straight ahead). */
inline constexpr double kAlgaeStagedReachM = 0.945;
/** Processor: mouth level with the ball's centre at the opening's mid-height (the opening starts
 * 7 in off the carpet, so a ball on the carpet can't go in), 8 cm short of the wall; the wheels
 * push it through. */
/* NOTE: the end effector is 19.7 in beyond the frame here, over the 18 in extension limit, and no
 * pose that puts the ball level at the opening is inside it (ArmSetpointTest). Not used in any
 * auto. */
inline constexpr Setpoint kProcessor{"PROCESSOR", 11.02, 0.003, -88.85, 0.82};
/** Barge shots clear the rim with the entire ball before it falls into the net. */
inline constexpr Setpoint kBarge{"BARGE", 91.0, 0.897, -113.83, 0.0};
inline constexpr Setpoint kBargeBack{"BARGE_BACK", 85.0, 0.905, -44.5, 0.0};

/**
 * The elevator comes in to (this - 4 cm) for a long pivot swing (m), so the end effector never
 * sweeps the field at full reach.
 */
inline constexpr double kSafeExtensionM = 0.12;
/**
 * The swing may start once the elevator is in under this (m), while it finishes coming in.
 * Sim characterization: 0.25 m keeps every wheel down; a wheel lifts from 0.40 m.
 */
inline constexpr double kSwingStartExtensionM = 0.25;
/** The pivot is "near" its goal inside this band (deg; the elevator and wrist then go to the goal),
 * and stops being near outside the wider one (hysteresis). Sim characterization: extending in the
 * last 15 deg of the swing keeps every wheel down; a wheel lifts from 25 deg. */
inline constexpr double kPivotNearDeg = 15.0;
/** The wrist waits here (in line with the elevator, as in the CAD) while the pivot swings, unless
 * its goal angle is clear the whole way (Superstructure::SwingWristAngle). */
inline constexpr double kWristTravelDeg = 0.0;
/** Clearance the end effector keeps from the carpet and bumpers while the arm moves (m). */
inline constexpr double kSwingClearanceM = 0.02;
inline constexpr double kPivotFarDeg = 19.0;
/**
 * Leaving the reef from back L4: the pivot tilts forward to here with the elevator still out,
 * which takes the end effector out from over the branches, and the elevator then comes in
 * without the robot having to back away first (at 85 deg it is clear from the scoring distance).
 */
inline constexpr double kBackExitPivotDeg = 80.0;

/**
 * Sweeping a reef algae off on the way down from back L4 (Superstructure::SetKnockReefAlgae): the
 * elevator comes straight in with the pivot tilted this far forward of the scoring angle (deg;
 * sim: at 0 the end effector grazes the branch it scored on by 10 mm, from 1.5 to 3.5 it is
 * clear and takes the algae off, past 5 it misses the algae), and the end effector is through
 * the algae once the elevator is in to kKnockDoneExtensionM (m).
 */
inline constexpr double kKnockTiltDeg = 2.5;
inline constexpr double kKnockDoneExtensionM = 0.30;
/**
 * The extension limit while the arm moves (Superstructure::ApplyArm): the elevator is kept this
 * far inside it (m), for the pivot where it will be this far ahead (s) and the wrist's next
 * stretch (deg). At or under kReachElevatorInM the elevator counts as in, and within
 * kReachPivotArrivedDeg of its target the pivot counts as arrived.
 */
inline constexpr double kReachMarginM = 0.015;
inline constexpr double kReachLookaheadS = 0.10;
inline constexpr double kReachWristAheadDeg = 25.0;
inline constexpr double kReachElevatorInM = 0.015;
inline constexpr double kReachPivotArrivedDeg = 3.0;
/** Under this the pivot is flat (deg): the wrist turns to and from the ground pose there. */
inline constexpr double kReachFlatPivotDeg = 6.0;

}  // namespace arm_setpoints

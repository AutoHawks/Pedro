/*
 * ===========================================================================
 * Limelight 3A -- AprilTag targeting, with turn-toward-tag drive
 * ===========================================================================
 *
 * WHAT THIS IS
 *   The AprilTag targeting test, plus two behaviours on top of it:
 *     - normal mecanum driving on the sticks, and
 *     - an armed "aim + grid" mode where the robot drives in a fixed field
 *       frame while the camera keeps the chosen tag centred.
 *
 *   Every frame it:
 *     1. reads every AprilTag the Limelight can see,
 *     2. drops the ones the ID gate excludes (see THE APRILTAG ID GATE),
 *     3. converts the rest into LLTarget objects,
 *     4. ORDERS that list with one strategy (see the next section),
 *     5. takes the first entry of the ordered list as "the target",
 *     6. works out the turn command that would put that target in the middle
 *        of the camera,
 *     7. reads and snaps the left stick, then sends translation and rotation
 *        to the four drive motors (see DRIVING AND AIMING).
 *
 *   Step 6 is the same predictor + fine-zone pulse logic used by
 *   "Limelight: Test", so the turn number here is the number that OpMode
 *   drives with.
 *
 *   The camera half still runs on a robot with no drivetrain configured: the
 *   motors are optional, and the screen says so if they are missing.
 *
 * ---------------------------------------------------------------------------
 * DRIVING AND AIMING
 * ---------------------------------------------------------------------------
 *   DISARMED (how it starts) is ordinary mecanum driving:
 *       left stick   translate in the robot's own frame
 *       right stick  rotate
 *
 *   ARMED (hold RB) is "aim + grid":
 *       left stick   translate in a FIXED field frame anchored to the heading
 *                    the robot held just before RB was pressed, so the chassis
 *                    heading stops mattering: push forward and it drives the
 *                    same compass direction however the robot is turned
 *       rotation     the AprilTag aim owns it while a tag is in view; with no
 *                    tag in view the right stick rotates instead, so the driver
 *                    can turn to find one. Nothing rotates on its own.
 *
 *   Translation and aim are independent: the aim only ever fills in the turn
 *   command. Arming, having a tag, losing a tag, or the aim being busy can
 *   never stop, scale, or redirect the left stick. The only difference is that
 *   the stick vector is expressed in the grid frame instead of the robot frame.
 *
 *   The control loop is split in two on purpose. Everything drive-critical (RB
 *   arming, the D-pad sign/alliance switches, reading the sticks, mixing onto
 *   the wheels) runs first and unconditionally. The camera, the aim, the
 *   mechanism and the telemetry run inside a try/catch. If any of those throw,
 *   the reason appears on the "Fault" line and the robot still drives. A dead
 *   camera must never mean a robot that will not move. The "Wheels" line shows
 *   the four powers as actually written, which is the last thing this code can
 *   do: nonzero there and still wheels means wiring, a hub port or a brake.
 *
 *   RB is a HOLD: keep it down to stay armed, let go to disarm. The grid frame
 *   re-anchors on every press to wherever the robot was last facing.
 *
 *   Both modes snap the stick DIRECTION onto the nearest of the eight 45 deg
 *   spokes whenever it is within SNAP_WINDOW_DEG (4 deg). Holding the stick at
 *   89 deg therefore becomes exactly 90 deg -- a pure sideways strafe with no
 *   forward creep -- and 43 deg becomes exactly 45. The magnitude is kept, so
 *   speed is unaffected. The "Drive" line shows the raw and snapped angles
 *   whenever the snap actually changed something.
 *
 *   While ARMED the aim's turn power is derated by how hard you are driving:
 *   a full stick leaves the aim only about half its cap, so translating does
 *   not carve a curve. Let go of the stick for IDLE_BOOST_MS (0.5 s) and the
 *   aim gets the bigger parked cap and swings round briskly. The "Turn" line
 *   shows BOOST while that is active.
 *
 *   Range boost: the aim command is scaled up when the tag is CLOSE in a
 *   straight line. At AIM_RANGE_NEAR_M or closer it is boosted
 *   (1 + AIM_RANGE_BOOST), it falls linearly back to 1.0x at AIM_RANGE_FAR_M,
 *   and holds 1.0x further out. AIM_RANGE_BOOST is a fraction:
 *   0.60 = +60% at close range. The range is read from the live Limelight pose
 *   every frame, armed or not, so the boost is already in place the instant RB
 *   is pressed. The "Aim" line shows it as "boost 1.60x". A tag with no pose
 *   solve reads 1.00x.
 *
 *   Note: while you are translating, MOVE_AIM_DERATE shrinks the aim's cap, so
 *   the boost is applied to that smaller cap. The full boost is most visible
 *   parked (after IDLE_BOOST_MS), where the aim uses the bigger idle cap.
 *
 *   Detection latency: the Limelight is polled at 100 Hz and the control loop
 *   runs faster still, while the Driver Station screen refreshes at 25 Hz. The
 *   motors therefore react to a fresh frame within a few milliseconds; only
 *   the numbers on screen lag behind.
 *
 *   Sign: txnc > 0 means the tag is right of centre, and a positive turn means
 *   clockwise, so the targeting maths needs no flip. The single flip is
 *   yawSign in drive(), and it is a LIVE switch because it depends on how the
 *   chassis is built, not on the maths: D-pad left flips it while running.
 *
 * ---------------------------------------------------------------------------
 * SHOOTER MECHANISM  (manual, same controls as the match OpMode)
 * ---------------------------------------------------------------------------
 *   Every part is a switch, so the mechanism behaves exactly as it does in
 *   pidShooter and the drivers' muscle memory transfers:
 *
 *       X   flywheel ON                      A   flywheel OFF
 *       Y   floor intake ON                  B   floor intake OFF
 *       LB  feed wheel toggle (half power)
 *
 *   Flywheel velocity is distance-based when a live tag has a valid range:
 *   SHOOTER_TARGET_TICKS at SHOOTER_RANGE_NEAR_M or closer, rising linearly
 *   to SHOOTER_TARGET_TICKS * (1 + SHOOTER_RANGE_BOOST) at
 *   SHOOTER_RANGE_FAR_M or farther. With no tag/range it uses
 *   SHOOTER_TARGET_TICKS. Nothing here clamps motor output; edit
 *   SHOOTER_TARGET_TICKS and SHOOTER_RANGE_BOOST for tuning.
 *
 *   The blocker servo is gone: it is parked closed at init and never driven.
 *   RB belongs to the aim now, so it is not a mechanism button.
 *
 *   The flywheel uses the SDK's own velocity PID, exactly as the proven
 *   pidShooter OpMode does: RUN_USING_ENCODER with
 *   setVelocityPIDFCoefficients(300, 0, 0, 10), and setVelocity() receives
 *   ENCODER TICKS PER SECOND, not RPM. With SHOOTER_TARGET_TICKS = 1100,
 *   the base target is about 2,357 rpm at 28 counts per revolution. The motor
 *   controller holds each range-scaled target, so a ball or battery sag is
 *   corrected without any loop in this file.
 *
 *   Nothing is sequenced: spin the wheel with X, then toggle the feed with LB.
 *   That is the same order the match code needs.
 *
 *   The "Shooter" line shows on/off, actual vs target ticks, RPM, and the feed
 *   state. If a motor spins the wrong way, flip its setDirection() line in
 *   initShooter().
 *
 *   This runs whether or not the Limelight is connected, so the mechanism can
 *   be tested on its own.
 *
 * ---------------------------------------------------------------------------
 * THE THREE ORDERING STRATEGIES  (this is the part you edit)
 * ---------------------------------------------------------------------------
 *   Exactly ONE of the three blocks marked "STRATEGY A / B / C" defines
 *   orderTargets(). The other two are commented out.
 *
 *   To pick a strategy: delete the two blocks you do not want. The block that
 *   is left is then the only definition of orderTargets(), so it is the one
 *   that runs. There is no mode constant to change and no switch to edit.
 *
 *     A  BY TAG FACING  front-on tag first           (tag that faces us)
 *     B  BY POSITION    smallest |tx| first          (most centred in view)
 *     C  RANDOM         shuffled every frame         (test / sanity check)
 *
 *   Uncomment the one you want BEFORE deleting the one that is active,
 *   otherwise the file stops compiling in between.
 *
 *   Because the caller only ever takes list.get(0), "ordering" and "choosing"
 *   are the same operation. That is why one sort is all it takes.
 *
 * ---------------------------------------------------------------------------
 * TEAM / ALLIANCE
 * ---------------------------------------------------------------------------
 *   Each alliance owns a contiguous block of AprilTag IDs, and the two blocks
 *   do not overlap:
 *
 *       RED    31 - 37
 *       BLUE   38 - 45
 *
 *   Only the active team's block can become a candidate. A tag from the other
 *   block is dropped in buildTargets() exactly like a tag that was never in
 *   view, so the ordering strategy never sees it either.
 *
 *   CHOOSING THE ALLIANCE BEFORE START
 *   The Driver Station shows the alliance on the FIRST line of telemetry,
 *   before anything else:
 *
 *       === ALLIANCE ===   >>> RED <<<     BLUE
 *       Tags               RED 31-37   |   BLUE 38-45
 *       >>> CHANGE TEAM <<<  D-pad RIGHT, then press START
 *
 *   The active team is the one wrapped in >>> <<<. D-pad right flips it at
 *   INIT (nothing else responds before START, so a stray button cannot start
 *   the shooter or arm the aim while the robot is being carried). The choice
 *   carries into the match, and D-pad right still flips it live if needed.
 *   The "In view" line then shows how many tags of each block are visible, so
 *   a wrong selection is obvious immediately.
 *
 *   TEAM_RED_START is only the boot value; D-pad right flips the alliance live
 *   and clears any held target, so one robot can be switched between red and
 *   blue without recompiling. Switching also resets the ID gate to "any" if it
 *   was pointing at the other team's block.
 *
 *   The gate cycle is alliance-aware: it only offers "any" plus the active
 *   team's IDs that are actually in view.
 *
 *   STICKY PICK: after the strategy orders the list, applyStickyPick() keeps
 *   the ID the robot is already locked onto at the front while that ID is
 *   still in the LIVE frame. Two near-equal tags therefore cannot swap the
 *   pick and twitch the aim. The lock is renewed only by a live frame and is
 *   released after STICKY_HOLD_MS (1.5 s) without one. Switching alliance,
 *   stepping the gate, changing pipeline, or gamepad2 B all clear it.
 *
 * ---------------------------------------------------------------------------
 * THE APRILTAG ID GATE
 * ---------------------------------------------------------------------------
 *   An AprilTag has an ID: the whole number encoded in the tag itself (0, 1,
 *   2, 3, ... depending on the family). A frame can contain several tags at
 *   once, so this OpMode has a gate that decides which IDs are even allowed to
 *   become candidates:
 *
 *       TARGET_ID_GATE = -1   no gate, every tag in view is a candidate
 *       TARGET_ID_GATE =  3   only tag #3 is a candidate
 *
 *   The gate is applied in buildTargets(), AFTER the team filter and BEFORE
 *   the ordering strategy, so a strategy never has to know either exists. A
 *   tag that fails either check is dropped exactly like a tag that was never
 *   in view.
 *
 *   At runtime Back / Start walk the gate through "any" plus the IDs actually
 *   in view, so you can point at any tag without recompiling:
 *
 *       Start   next ID       (-1 -> #2 -> #5 -> -1 ...)
 *       Back    previous ID
 *
 *   TARGET_ID_GATE is only the STARTUP value. If the gate is set to an ID that
 *   is not in view, the target reads "none" on purpose -- that is the gate
 *   doing its job, not a detection failure.
 *
 * ---------------------------------------------------------------------------
 * WHAT IT PRINTS
 * ---------------------------------------------------------------------------
 *   === ALLIANCE ===  the active team, wrapped in >>> <<<, first line on screen
 *   Tags        both teams' ID blocks, so the mapping is never in doubt
 *   >>> CHANGE TEAM <<<  D-pad RIGHT hint (shown only before START)
 *   Limelight   connection state and how the device was found
 *   Camera      pipeline index/type, fps, temperature, CPU
 *   Result      frame age, capture latency, tag count
 *   Order       which strategy is compiled in
 *   In view     how many RED and how many BLUE tags are visible right now
 *   Gate        the active ID gate and every ID currently visible
 *   Turn        armed/disarmed, live sign, the turn command in use, BOOST
 *   Drive       stick frame (robot / grid + heading), snapped stick angle,
 *               stick magnitude, and the translation that actually reached the
 *               mixer after the grid frame was applied ("-> fwd/str")
 *   Wheels      the four wheel powers as actually written to the motors. If
 *               these are nonzero and the robot is still, the fault is wiring,
 *               a hub port or a brake, not this code.
 *   Fault       the first exception caught in the running loop, if any. The
 *               loop is split so that a camera, aim, mechanism or telemetry
 *               fault can never stop the drivetrain: the sticks keep working
 *               and this line says what broke.
 *   Aux motors  every configured DcMotor that is not one of the four drive
 *               motors (shooter, intake, ...). Discovery only: not powered.
 *   Intake      on/off and power (Y on, B off)
 *   Shooter     flywheel on/off, actual / target ticks per second, RPM, feed
 *   Blocker     parked closed; the servo is no longer driven
 *   Config motors  every DcMotor name the hub actually has (only shown when
 *               the four drive motors could not be found, so a config typo is
 *               visible on the Driver Station instead of guessed at)
 *   Target      the chosen tag: family, id, tx/ty, raw area, range, facing.
 *               Prefixed
 *               "HELD" when the current frame has no tag and the line is just
 *               remembering the last one.
 *   Aim         error, error rate, predicted error, turn command, range boost
 *   List        the whole ordered list, first few entries
 *
 * ---------------------------------------------------------------------------
 * WHEN THE TARGET DISAPPEARS
 * ---------------------------------------------------------------------------
 *   Losing the tag must not leave the robot rotating. The aim only runs on a
 *   tag that is in the CURRENT frame:
 *
 *       tag in frame     aim normally, turn toward it
 *       tag gone         turn command is exactly 0, so the drivetrain brakes
 *                        and stays put -- the robot never rotates on its own.
 *                        If RB is still held, the right stick rotates again,
 *                        so the driver can turn to find a tag by hand. The
 *                        predictor and any half-finished fine pulse are reset,
 *                        so the next tag is approached from rest instead of
 *                        inheriting a stale lead.
 *
 *   The last target is still remembered for HOLD_LAST_MS, but only to keep the
 *   screen readable; it is shown as "HELD" and is never used to steer. That is
 *   the difference between a display cache and a control input.
 *
 * ---------------------------------------------------------------------------
 * CONTROLS
 * ---------------------------------------------------------------------------
 *   left stick ......... drive (snaps to 8 spokes within 4 deg)
 *   right stick ........ rotate, when disarmed or when no tag is in view
 *   RB (hold) .......... aim + grid: keep held to track the focused tag
 *
 *   Shooter mechanism, same as the match OpMode:
 *   X / A .............. flywheel on / off (1100 ticks/s)
 *   Y / B .............. floor intake on / off
 *   LB ................. feed wheel toggle (half power)
 *
 *   Aim and camera:
 *   D-pad left ......... flip the drivetrain turn direction, live
 *   D-pad right ........ switch alliance RED <-> BLUE (works at INIT and live)
 *   D-pad up / down .... flower ramp up / down
 *   Back / Start ....... previous / next AprilTag ID gate ("any", then each
 *                        ID of the active team currently in view)
 *
 *   Optional second controller (debug, never needed in a match):
 *   X .................. reload the active pipeline
 *   Y .................. restart the Limelight stream
 *   B .................. drop the held target and the sticky lock
 *   D-pad up / down .... previous / next pipeline (0 - 9)
 *   D-pad left / right . nudge the camera mount yaw, 0.5 deg (see CAMERA
 *                        MOUNT YAW); copy the value into the constant
 *
 * ---------------------------------------------------------------------------
 * CAMERA MOUNT YAW
 * ---------------------------------------------------------------------------
 *   If the robot consistently settles a few degrees off a tag -- the same few
 *   degrees for red and blue -- the Limelight is twisted on its bracket. That
 *   is one physical number, so there is one constant:
 *   CAMERA_MOUNT_YAW_DEG. Positive points the robot further RIGHT of the tag,
 *   negative further LEFT. Dial it in with gamepad2 D-pad left / right and
 *   watch the "cam" number on the Aim line, then bake the final value into the
 *   constant.
 *
 * ---------------------------------------------------------------------------
 * BEFORE TAGS CAN APPEAR
 * ---------------------------------------------------------------------------
 *   The active pipeline has to be a fiducial / AprilTag pipeline. If the
 *   Limelight is still on a colour pipeline the screen will say
 *   "tags 0  pipe 0 (color)" and that is expected, not a fault.
 *
 *   Importing a ready-made 36h11 pipeline: in the Limelight web UI open
 *   Pipelines, switch to a FREE slot (not the one your colour pipeline lives
 *   in), and drag the .vpr file in.
 *
 * ---------------------------------------------------------------------------
 * REUSING THIS IN A DRIVING OPMODE
 * ---------------------------------------------------------------------------
 *   The parts worth copying are small and self-contained:
 *
 *     buildTargets(LLResult, int, int, int)
 *                                 turn the raw SDK result into LLTarget
 *                                 objects; the first int is the ID gate
 *                                 (-1 = any), the last two are the alliance's
 *                                 lowest and highest allowed tag IDs
 *     orderTargets(List)          the strategy you chose
 *     aimTurn(LLTarget, long)     the turn command, in -1..1
 *     drive(axial, lateral, yaw)  the mecanum mixer, with yawSign in it
 *
 *   Then in your loop:
 *
 *     List<LLTarget> targets = buildTargets(result, -1, 31, 37);   // red
 *     orderTargets(targets);
 *     double turn = targets.isEmpty() ? 0.0 : aimTurn(targets.get(0), now);
 *     drive(axial, lateral, turn);        // turn > 0 = clockwise / right
 *
 *   This file is deliberately not a subclass of anything, so it can be copied
 *   into any project without dragging a base class along.
 *
 * ---------------------------------------------------------------------------
 * PORTABILITY
 * ---------------------------------------------------------------------------
 *   Self-contained: only the FTC SDK and a Limelight 3A are needed. The device
 *   is found by any of the names below, by any Limelight3A in the robot
 *   configuration, or by a direct Ethernet-over-USB connection at 172.29.0.1
 *   when the configuration does not list it yet.
 *
 *   The drive motors are found the same way, by candidate name lists, so the
 *   file moves between robots unchanged as long as one of the listed names
 *   exists in the configuration. A robot with no drive motors still runs the
 *   camera half.
 *
 *   OnBotJava needs the file name and the class name to match, so this file is
 *   "apriltagtargeting.java" with class "apriltagtargeting". In Android Studio
 *   rename both together (AprilTagTargeting.java / AprilTagTargeting).
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.SerialNumber;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRampSubsystem;

import java.lang.reflect.Constructor;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Enumeration;
import java.util.List;
import java.util.Random;
import java.util.SortedSet;

@TeleOp(name = "Limelight: AprilTag Targeting", group = "Limelight")
public class apriltagtargeting extends LinearOpMode {

    // ---------------------------------------------------------------------
    // Device names. The first name that exists in the robot configuration
    // wins. Add your own names here; no other change is needed.
    // ---------------------------------------------------------------------
    private static final String[] LIMELIGHT_NAMES = {
            "limelight", "Limelight", "limelight3a", "Limelight3A"
    };
    // Used only for the direct connection, when the configuration does not
    // list the Limelight yet.
    private static final String LIMELIGHT_OBJECT_NAME   = "limelight";
    private static final String LIMELIGHT_IP            = "172.29.0.1";
    private static final String LIMELIGHT_SUBNET_PREFIX = "172.29.";

    // ---------------------------------------------------------------------
    // Drive motor names. Same candidate-list idea as the Limelight: the first
    // name that exists in the robot configuration wins, and the rest are
    // ignored. Both the "leftFront" style and the "frontLeft" style are
    // listed so this file survives being moved between the team's robots.
    // ---------------------------------------------------------------------
    private static final String[] LEFT_FRONT_NAMES  = { "leftFront",  "frontLeft",  "fl", "lf" };
    private static final String[] LEFT_REAR_NAMES   = { "leftRear",   "backLeft",   "leftBack", "bl", "lr" };
    private static final String[] RIGHT_FRONT_NAMES = { "rightFront", "frontRight", "fr", "rf" };
    private static final String[] RIGHT_REAR_NAMES  = { "rightRear",  "backRight",  "rightBack", "br", "rr" };

    // ---------------------------------------------------------------------
    // Shooter motor names. Same candidate-list idea. "intake" is the floor
    // intake, "shooter" is the flywheel, "shooterIntake" is the feed wheel
    // that pushes a ball into the flywheel.
    // ---------------------------------------------------------------------
    private static final String[] INTAKE_NAMES  = { "intake", "Intake" };
    private static final String[] SHOOTER_NAMES = { "shooter", "Shooter", "flywheel" };
    private static final String[] FEED_NAMES    = { "shooterIntake", "shooter_intake",
            "feed", "Feed" };
    private static final String[] INTAKE_L_NAMES = { "intakeServoL", "intake_servo_l" };
    private static final String[] INTAKE_R_NAMES = { "intakeServoR", "intake_servo_r" };
    private static final String[] BLOCKER_NAMES  = { "blocker", "Blocker" };

    // ---------------------------------------------------------------------
    // Shooter mechanism -- manual, exactly like the match OpMode pidShooter
    // ---------------------------------------------------------------------
    // Nothing here is automatic: every part is a switch, so the mechanism
    // behaves the same on this robot as it does in a match.
    //
    //   X   flywheel on                           A   flywheel to 0
    //   Y   floor intake on                         B   floor intake off
    //   LB  feed wheel toggle (0.5)
    //
    // The blocker servo is gone: nothing drives it any more, so it is parked
    // closed at init and left alone. RB is now the aim button (see below).
    private static final double INTAKE_POWER      = 1.0;    // floor intake
    private static final double FEED_POWER        = 0.50;   // shooterIntake, half

    // ---------------------------------------------------------------------
    // Flywheel speed -- the SDK's own velocity PID
    // ---------------------------------------------------------------------
    // This is deliberately the same mechanism as the proven pidShooter OpMode:
    // the flywheel is a DcMotorEx in RUN_USING_ENCODER, and the motor
    // controller holds a velocity for us.
    //
    //     setVelocityPIDFCoefficients(P, I, D, F)  = (300, 0, 0, 10)
    //     setVelocity(SHOOTER_TARGET_TICKS * shooterRangeScale(rangeM))
    //
    // SHOOTER_TARGET_TICKS is ENCODER TICKS PER SECOND, not RPM -- that is what
    // setVelocity() takes. At 28 counts per revolution, 1100 t/s is
    // about 2357 rpm at the motor shaft at SHOOTER_GEAR_RATIO = 1.
    // If you want a true 1,200 rpm instead, the number is 576.
    //
    // SHOOTER_TARGET_TICKS is the velocity at/below SHOOTER_RANGE_NEAR_M (and
    // when no valid tag range is available). Farther tags add up to
    // SHOOTER_RANGE_BOOST, reaching it at SHOOTER_RANGE_FAR_M. There is no
    // separate output-speed clamp in this file.
    private static final double  SHOOTER_TARGET_TICKS = 1100.0;
    private static final double  SHOOTER_RANGE_NEAR_M = 2.5;
    private static final double  SHOOTER_RANGE_FAR_M  = 4.2;
    private static final double  SHOOTER_RANGE_BOOST  = 0.50;   // +50% at FAR
    private static final double  SHOOTER_PID_P        = 300.0;
    private static final double  SHOOTER_PID_I        = 0.0;
    private static final double  SHOOTER_PID_D        = 0.0;
    private static final double  SHOOTER_PID_F        = 10.0;

    // Blocker servo. 0 = closed, 0.5 = open, same as pidShooter.
    private static final double  BLOCKER_CLOSED       = 0.0;
    private static final double  BLOCKER_OPEN         = 0.5;

    // Encoder -> RPM for the readout only. goBILDA 5202 motors have 28 counts
    // per revolution of the MOTOR shaft; set SHOOTER_GEAR_RATIO to the gearbox
    // ratio to display output-shaft RPM instead (e.g. 19.2 for a 19.2:1).
    private static final double SHOOTER_COUNTS_PER_REV = 28.0;
    private static final double SHOOTER_GEAR_RATIO     = 1.0;

    // ---------------------------------------------------------------------
    // Polling
    // ---------------------------------------------------------------------
    // How often the SDK polls the camera. The 3A pushes results as fast as the
    // pipeline runs, so poll at 100 Hz and always work from the newest frame.
    // Polling slower than the camera is what makes the aim feel late.
    private static final int    POLL_RATE_HZ      = 100;
    private static final int    PIPELINE_COUNT    = 10;
    private static final int    START_PIPELINE    = 0;

    // The control loop runs much faster than the camera. That is cheap, and it
    // means a fresh frame is picked up within a few milliseconds of arriving.
    // The small sleep stops the loop from starving the SDK's poll thread and
    // the IMU.
    private static final long   LOOP_SLEEP_MS        = 5;

    // telemetry.update() talks to the Driver Station and can block, so the
    // screen refreshes at 25 Hz while the control loop keeps running.
    private static final long   TELEMETRY_INTERVAL_MS = 40;

    // getStatus() is a separate HTTP call, so it is cached.
    private static final long   STATUS_REFRESH_MS = 1000;

    // A tag that drops out for a frame or two should not blank the screen, so
    // the last non-empty list is reused for this long. DISPLAY ONLY: the aim
    // never turns toward a held tag, otherwise a lost target would leave the
    // robot rotating at a tag that is already behind it.
    private static final long   HOLD_LAST_MS      = 500;
    // A result older than this counts as "no target" no matter what it says.
    private static final double MAX_RESULT_AGE_MS = 500.0;

    // Sticky pick: once the robot has locked onto a tag ID, it keeps that ID
    // at the front of the list while the tag is still in the CURRENT frame, so
    // a blink in the 3D pose or two near-equal tags cannot swap the pick and
    // twitch the aim. The lock is dropped when the ID has not been seen live
    // for this long, so it cannot latch onto a tag that has driven away.
    private static final long   STICKY_HOLD_MS    = 1500;

    private static final long   LOG_INTERVAL_MS   = 500;
    private static final int    MAX_LISTED        = 4;

    // ---------------------------------------------------------------------
    // AprilTag ID gate
    // ---------------------------------------------------------------------
    // Which tag IDs are allowed to become candidates.
    //
    //   -1   any tag (no gate). This is the default.
    //   >=0  only that exact tag ID. A tag #7 is the number printed on the tag,
    //        not its position in the list.
    //
    // This is only the STARTUP value. Back / Start change it at runtime, so you
    // can point at any tag without recompiling. Setting it to an ID that is not
    // in view is legal: the target simply reads "none" until that tag appears.
    private static final int    TARGET_ID_GATE    = -1;

    // ---------------------------------------------------------------------
    // Team AprilTags
    // ---------------------------------------------------------------------
    // Each alliance's tags are a contiguous block, so "which team" is a single
    // range check. A tag outside the active block is never a candidate, even
    // when the ID gate is "any".
    //
    //   RED    31 - 37
    //   BLUE   38 - 45
    //
    // =====================================================================
    // *****  EDIT ME: WHICH ALLIANCE THIS FILE BOOTS INTO  *****
    // =====================================================================
    // true  = RED   (tags 31-37)
    // false = BLUE  (tags 38-45)
    //
    // This is only the BOOT value. The alliance can also be picked on the
    // Driver Station before START -- D-pad RIGHT flips it, and the first
    // telemetry line shows >>> RED <<< or >>> BLUE <<<. Changing it here is
    // only needed when a robot should come up on a particular team without
    // anyone touching the controller.
    //
    // TEAM_RED_MIN..MAX and TEAM_BLUE_MIN..MAX below are the tag blocks; only
    // change those if the field's tag layout changes.
    private static final boolean TEAM_RED_START   = true;
    // =====================================================================

    private static final int     TEAM_RED_MIN     = 31;
    private static final int     TEAM_RED_MAX     = 37;
    private static final int     TEAM_BLUE_MIN    = 38;
    private static final int     TEAM_BLUE_MAX    = 45;

    // ---------------------------------------------------------------------
    // Tag facing
    // ---------------------------------------------------------------------
    // The field tags point outward from their structures, so a tag that is
    // presenting its FACE to the robot reads a yaw of about +/-180 deg in
    // camera space (its own +z axis points back at the camera). A tag turned
    // away reads near 0. "facingDeg" is therefore the distance from that
    // face-on yaw:
    //
    //     facingDeg = |TAG_FACE_ON_YAW_DEG - |yaw||
    //
    // 0 means "pointing straight at us", 180 means "back to us". The ordering
    // strategy prefers the smallest facingDeg, so the robot picks a tag it can
    // actually shoot at rather than the nearest one.
    //
    // If the Limelight on this robot reports a face-on tag as yaw ~0 instead,
    // set TAG_FACE_ON_YAW_DEG to 0.0 -- one number, no other change.
    private static final double TAG_FACE_ON_YAW_DEG = 180.0;

    // ---------------------------------------------------------------------
    // Aim -- copied from "Limelight: Test" so the numbers match
    // ---------------------------------------------------------------------
    // Aim at the camera CENTRE (txnc), not the crosshair (tx). The crosshair
    // can be dragged off-centre in the Limelight web UI; aiming on tx then
    // parks the target at the edge of the view.
    //
    // Sign convention used everywhere in this file:
    //   txnc > 0  -> the target is to the RIGHT of the camera centre
    //   turn > 0  -> the robot should rotate CLOCKWISE (to its right)
    // The two therefore have the same sign and no flip is applied here.
    // The flip lives in the drivetrain mixer, not in the targeting maths.
    private static final double TX_DEADBAND_DEG    = 1.0;
    private static final double AIM_KP             = 0.016;
    private static final double AIM_MIN_POWER      = 0.07;
    private static final double AIM_MAX_POWER      = 0.22;
    private static final double AIM_SLOW_ZONE_DEG  = 10.0;
    private static final double AIM_SLOW_MAX_POWER = 0.12;

    // Lead / predictor. The camera is slow compared with the control loop, so
    // by the time a new frame arrives the robot has already turned further.
    // Measure how fast the error is moving (deg/sec) and aim at where the
    // target WILL be after this lookahead, so the turn eases before it
    // overshoots instead of after.
    private static final double AIM_LOOKAHEAD_S    = 0.16;
    private static final double AIM_RATE_ALPHA     = 0.35;   // 0 = frozen, 1 = raw
    // Time constant for letting a stale lead die away when the tag has
    // stopped moving. Seconds, not frames, so the behaviour does not change
    // when the control loop rate changes.
    private static final double AIM_RATE_DECAY_S   = 0.25;
    private static final double AIM_MAX_RATE_DPS   = 300.0;

    // Fine zone: below this error do NOT turn continuously. The camera only
    // updates ~40x/sec, so even a slow continuous turn sweeps past the target
    // between frames. Turn for a short pulse instead, then brake and let the
    // next frame re-measure. This is what allows a small deadband without
    // overshoot.
    private static final double FINE_ZONE_DEG      = 6.0;
    private static final double FINE_PULSE_POWER   = 0.12;
    private static final double FINE_MS_PER_DEG    = 12.0;
    private static final double FINE_PULSE_MAX_MS  = 70.0;
    private static final long   FINE_COOLDOWN_MS   = 100;

    // ---------------------------------------------------------------------
    // Range-based aim speed
    // ---------------------------------------------------------------------
    // When the tag is close, more of the aim's turn budget is spent closing a
    // given bearing error, so scale the whole aim command up when close. The
    // change is LINEAR with distance:
    //
    //     NEAR or closer   1 + AIM_RANGE_BOOST, and it stays there
    //     halfway          halfway back to normal
    //     FAR or beyond    1.00x
    //
    // AIM_RANGE_BOOST is a FRACTION: 0.50 means +50%, 0.60 means +60%. So with
    // NEAR 2.4, FAR 3.8, BOOST 0.60 the scale falls 1.60 -> 1.00 across
    // 2.4 m -> 3.8 m and then holds 1.00x.
    //
    // The range comes from the live Limelight pose and is measured every frame,
    // armed or not, so the scale is already correct the instant RB is pressed.
    // A tag with no pose solve (negative range) gets the normal 1.0x.
    private static final double AIM_RANGE_NEAR_M = 2.5;   // full boost here
    private static final double AIM_RANGE_FAR_M  = 4.2;   // boost ends here
    private static final double AIM_RANGE_BOOST  = 0.15;  // +15% when close

    // ---------------------------------------------------------------------
    // Camera mount yaw
    // ---------------------------------------------------------------------
    // The Limelight is bolted to the robot, and it is almost never pointing
    // exactly along the chassis centreline. If the camera is twisted RIGHT on
    // its mount, then a tag that is dead ahead of the ROBOT sits to the LEFT
    // of the camera's crosshair, so the aim settles with the robot turned LEFT
    // of the tag. That is a property of the mount, not of the alliance: it
    // biases every tag the same way, red and blue alike.
    //
    // CAMERA_MOUNT_YAW_DEG cancels exactly that. It is the camera's yaw
    // relative to the chassis, in the same "positive = clockwise / to the
    // right" sense as txnc, and it is added to the camera error:
    //
    //     settles too far LEFT  -> camera twisted RIGHT -> POSITIVE value
    //     settles too far RIGHT -> camera twisted LEFT  -> NEGATIVE value
    //
    // Positive therefore makes the robot settle further RIGHT (clockwise) of
    // the tag, negative further LEFT. Dial it in with gamepad2 D-pad left /
    // right (AIM_TRIM_STEP_DEG per press), watch the "cam" readout on the Aim
    // line, then copy the number here so it survives a reboot.
    private static final double CAMERA_MOUNT_YAW_DEG = 0.0;
    private static final double AIM_TRIM_STEP_DEG    = 0.5;
    private static final double AIM_TRIM_LIMIT_DEG   = 45.0;

    // ---------------------------------------------------------------------
    // Turning toward the tag -- the drivetrain half
    // ---------------------------------------------------------------------
    // THE SIGN. Everything above this line speaks "positive turn = clockwise",
    // because a positive txnc means the tag sits to the right of the camera
    // centre. Turning clockwise moves the camera to the right, which reduces
    // that error. The one place the sign is inverted is drive().
    //
    // With the usual FTC mounting (left motors REVERSE, right FORWARD, so a
    // positive command drives both sides forward) a clockwise turn needs the
    // LEFT side to go forward and the right side to go back, so the flip is
    // +1 and the mixer does the rest. A robot whose motors are mounted or
    // named the other way round needs -1.
    //
    // Because that depends on the chassis, not on the maths, it is a live
    // switch: D-pad left flips it while the OpMode runs, and the Turn line
    // shows which way it is set. YAW_SIGN_START is only the value it boots
    // with.
    private static final double YAW_SIGN_START = 1.0;

    // Outer chassis cap on the aim, split into two cases:
    //   MOVING     the robot is translating, so the aim gets only a modest
    //              share of the wheels and is derated further the harder the
    //              stick is pushed (MOVE_AIM_DERATE). Driving stays straight.
    //   PARKED     no translation for IDLE_BOOST_MS, so the aim may use the
    //              bigger cap and swing the robot round briskly.
    private static final double TURN_MAX_POWER = 0.22;

    // Fraction of the moving aim cap removed at full stick. 0.45 means a
    // full-speed strafe leaves the aim about half its cap.
    private static final double MOVE_AIM_DERATE = 0.45;

    // ---------------------------------------------------------------------
    // Driving
    // ---------------------------------------------------------------------
    // Stick magnitude below this counts as centred: no translation, and the
    // idle timer keeps running.
    private static final double STICK_DEADZONE   = 0.05;

    // Direction snap. The stick angle is measured in 45 deg steps (0 = forward,
    // +90 = right), and anything within this many degrees of a step is pulled
    // exactly onto it. That is what stops a "89 deg" hold from slowly curving
    // the robot: it becomes exactly 90 and the perpendicular component is
    // exactly zero. The same window applies to the diagonals, so 43 deg
    // becomes exactly 45.
    private static final double SNAP_WINDOW_DEG  = 4.0;

    // Armed and not translating for this long: the aim is allowed to use the
    // bigger power cap below. Turning while driving stays gentle; turning
    // while parked can be brisk.
    private static final long   IDLE_BOOST_MS        = 500;
    private static final double AIM_MAX_POWER_IDLE   = 0.45;
    private static final double TURN_MAX_POWER_IDLE  = 0.50;

    // Name of the Control Hub IMU in the robot configuration. The hub is
    // mounted logo-up with the USB port facing the front of the robot, which
    // is the usual build; if the grid frame drifts the wrong way, this is the
    // pair of directions to change.
    private static final String IMU_NAME = "imu";

    // ---------------------------------------------------------------------
    // State
    // ---------------------------------------------------------------------
    private Limelight3A limelight;
    private boolean     limelightReady;
    private String      limelightError  = "";
    private String      limelightSource = "";
    private int         pipeline        = START_PIPELINE;

    // The live ID gate. Starts at the constant above and is changed by Back /
    // Start. -1 means "any tag".
    private int         idGate          = TARGET_ID_GATE;

    // The live alliance. D-pad right flips it, at INIT or during the match;
    // TEAM_RED_START is only the boot value.
    private boolean     teamRed         = TEAM_RED_START;

    private LLStatus cachedStatus;
    private long     cachedStatusMs;
    private boolean  cachedStatusValid;
    private long     lastLogMs;

    // Last non-empty frame, reused briefly so the display does not flicker.
    private List<LLTarget> heldTargets;
    private long           heldMs;
    // True when the current frame itself contained a target. A held list is
    // for the screen only; the aim never rotates toward a remembered tag.
    private boolean        targetLive;

    // Sticky pick: the tag ID currently locked, and when it was last seen in a
    // live frame. -1 means nothing is locked.
    private int            stickyId = -1;
    private long           stickySeenMs;

    // Aim predictor state.
    private boolean aimRateValid;
    private double  aimRateDps;
    private double  lastAimError;
    private long    lastAimMs;
    private long    lastAimCallMs;      // every call, for the time-based decay
    private long    pulseUntilMs;
    private double  pulseSign;
    // Values from the most recent aimTurn() call, kept for telemetry.
    private double  aimError;
    private double  aimPredicted;
    // Live range-based multiplier on the aim command. 1.0 = no change; up to
    // 1 + AIM_RANGE_BOOST at close range. Refreshed every loop from the frame.
    private double  aimRangeScale = 1.0;
    // Live camera mount yaw, degrees. Starts at the constant above and is
    // nudged with gamepad2 D-pad left / right.
    private double  cameraMountYawDeg = CAMERA_MOUNT_YAW_DEG;

    // Only used by STRATEGY C. Harmless when that block is deleted.
    private final Random random = new Random();

    // Drivetrain. driveReady stays false when the four motors are not all in
    // the robot configuration; the camera half then runs on its own.
    private DcMotor leftFront;
    private DcMotor leftRear;
    private DcMotor rightFront;
    private DcMotor rightRear;
    private boolean driveReady;
    private boolean driveBoundByElimination;   // names were guessed; verify
    private String  driveError = "";

    // Turning is armed by Y, never at START, so the robot cannot move before
    // the driver has seen the camera numbers.
    private boolean turnEnabled;

    // Live drivetrain sign, flipped by D-pad left. See YAW_SIGN_START.
    private double yawSign = YAW_SIGN_START;

    // IMU. gridReady means the grid anchor was captured at the last arm, so
    // the sticks can be read in that fixed frame.
    private IMU     imu;
    private boolean imuReady;
    private boolean lastImuReadOk;        // did the last imuYawDeg() read succeed?
    private String  imuError = "";
    private double  gridYawZeroDeg;
    private boolean gridReady;

    // Heading the robot held while it was NOT aiming, refreshed every loop.
    // Arming anchors the grid to this, so the reference is the heading from
    // before RB was pressed rather than a sample taken after it.
    private double  lastDisarmedHeadingDeg;
    private boolean lastHeadingValid;

    // Sticks, refreshed once per loop by readSticks().
    private double  stickLateral;
    private double  stickAxial;
    private double  stickAngleDeg;
    private double  stickRawAngleDeg;
    private double  stickMag;
    private boolean stickSnapped;
    private long    lastMoveMs;
    private boolean idleBoost;

    // The turn value handed to the mixer this frame, for telemetry.
    private double  driveYawCmd;
    // The translation actually handed to the mixer, AFTER the grid frame has
    // been applied. Telemetry only: lets "the robot will not move" be split
    // into "the command is zero" (code) vs "the command is fine" (hardware).
    private double  driveAxialCmd;
    private double  driveLateralCmd;
    // The four wheel powers as they were last written. This is the end of the
    // chain: if these are not zero and the robot is still, nothing above this
    // line is at fault.
    private double  wheelFl, wheelFr, wheelBl, wheelBr;

    // True when the camera / aim half of the loop threw. The aim is then
    // abandoned for that frame so the right stick can rotate the robot: a
    // camera fault must never leave the driver with a robot that can neither
    // translate nor turn.
    private boolean aimFault;
    // First exception seen in the running loop, and how many times the loop
    // has caught one. Shown on the Driver Station so a fault is never silent.
    private String  faultText = "";
    private int     faultCount;
    // Throttles the drive re-init retry while !driveReady.
    private long    lastDriveRetryMs;

    // Every configured DcMotor that is NOT one of the four drive motors,
    // resolved once at INIT. Pure discovery: nothing here is powered.
    private String  auxMotorSummary = "?";

    // Shooter mechanism. Any of these can be null on a robot without the
    // mechanism; every write is null-checked.
    private DcMotor  intakeMotor;
    private DcMotorEx shooterMotor;      // velocity PID lives on DcMotorEx
    private DcMotor  feedMotor;
    private CRServo  intakeServoL;
    private CRServo  intakeServoR;
    private Servo    blocker;
    private FlowerRampSubsystem flowerRamp;

    // Manual switch states, exactly like pidShooter: X/A drive the flywheel,
    // Y/B the floor intake, LB the feed wheel. RB aims (handled below).
    private boolean  shooterOn;
    private boolean  intakeOn;
    private boolean  feedOn;
    private boolean  blockerOpen;
    private double   blockerCmd = Double.NaN;   // last position written
    private boolean  prevArmTrigger;            // RB edge, previous loop
    private double   shooterRpm;
    private double   shooterTicks;       // measured ticks per second
    private double   shooterTargetTicks = SHOOTER_TARGET_TICKS;   // commanded t/s

    private boolean prevDpadUp, prevDpadDown, prevDpadLeft, prevDpadRight;
    private boolean prevA, prevB, prevX, prevY;
    private boolean prevLeftBumper;
    // ID gate lives on Back / Start: LB is the feed wheel and RB now aims.
    private boolean prevBack, prevStart;
    // Debug helpers on the optional second controller.
    private boolean prevPad2X, prevPad2Y, prevPad2B;
    private boolean prevPad2DpadUp, prevPad2DpadDown;
    private boolean prevPad2DpadLeft, prevPad2DpadRight;

    // ---------------------------------------------------------------------
    // OpMode
    // ---------------------------------------------------------------------

    @Override
    public void runOpMode() {
        initLimelight();
        initDrive();
        initAuxMotors();
        initShooter();
        flowerRamp = new FlowerRampSubsystem(hardwareMap);
        initImu();

        // Say the starting alliance once in the log too, so the match log
        // records which team this run was configured for.
        System.out.println(String.format(
                "[Target] ALLIANCE %s  (tags %d-%d)  -- D-pad RIGHT at INIT to change",
                teamName(), teamMin(), teamMax()));

        // Live values while sitting at INIT, so the pipeline can be checked
        // before START -- and D-pad right picks the alliance here, before the
        // match, with the choice carried into the run. NOTHING in here can
        // kill the OpMode before START.
        while (!isStarted() && !isStopRequested()) {
            LLResult raw = null;
            try {
                raw = poll();
            } catch (RuntimeException e) {
                recordFault(e);
            }
            try {
                handleInitSelection();
            } catch (RuntimeException e) {
                recordFault(e);
            }
            try {
                show(raw, null, null, 0.0, 0.0);
            } catch (RuntimeException e) {
                recordFault(e);
            }
            try {
                telemetry.update();
            } catch (RuntimeException ignored) {
                // screen trouble; keep INIT alive
            }
            sleep(50);
        }

        long lastTelemetryMs = 0;
        try {
            while (opModeIsActive()) {
                long now = System.currentTimeMillis();

                // ---- 1. drive-critical controls, before anything else ------
                // Arming (RB), the live yaw-sign flip and the alliance switch
                // live here, on their own, because the drivetrain depends on
                // them. Nothing below can skip them.
                try {
                    handleDriveControls();
                } catch (RuntimeException e) {
                    recordFault(e);
                }

                try {
                    handleRampControls();
                } catch (RuntimeException e) {
                    recordFault(e);
                }

                // ---- 2. camera + aim + mechanism ---------------------------
                // Wrapped. If the Limelight, the tag maths or the shooter
                // throws, the reason is kept for the screen, the aim is
                // dropped for this frame, and step 3 still runs. A camera
                // fault must never leave the robot unable to drive.
                LLResult raw = null;
                List<LLTarget> targets = new ArrayList<>();
                LLTarget chosen = null;
                double turn = 0.0;
                double shooterRangeM = -1.0;
                boolean faulted = false;
                boolean sticksRead = false;
                try {
                    // Sticks first, before anything else can throw, and before
                    // the aim reads idleBoost/stickMag. Can't throw; if it
                    // ever did, step 3 reads them again.
                    readSticks(now);
                    sticksRead = true;

                    raw = poll();
                    // The gate is applied to the RAW frame, so the bumper
                    // cycle below always sees every tag that is actually in
                    // view.
                    handleButtons(raw);

                    targets = buildTargets(raw, idGate, teamMin(), teamMax());

                    // "Live" means this frame actually contained a target. A
                    // held list is kept for the screen only: aiming at a
                    // remembered tag is how a robot ends up spinning after the
                    // tag has gone.
                    boolean live = !targets.isEmpty();
                    targetLive = live;

                    if (live) {
                        heldTargets = targets;
                        heldMs = now;
                    } else if (heldTargets != null && now - heldMs <= HOLD_LAST_MS) {
                        targets = heldTargets;
                    } else {
                        heldTargets = null;
                    }

                    // The strategy decides the order; the first entry is the
                    // pick. Then the sticky rule keeps the ID already locked
                    // in front, as long as that ID is still in the live frame.
                    orderTargets(targets);
                    applyStickyPick(targets, live, now);
                    chosen = targets.isEmpty() ? null : targets.get(0);
                    shooterRangeM = (live && chosen != null)
                            ? chosen.rangeM : -1.0;

                    // Range-based aim speed, refreshed from the live pose
                    // every loop -- armed or not -- so the boost is already
                    // correct the moment RB is pressed. A remembered (held)
                    // target was not seen this frame, so it does not feed the
                    // range: fall back to 1.0.
                    aimRangeScale = (live && chosen != null)
                            ? rangeSpeedScale(chosen.rangeM)
                            : 1.0;
                    if (!Double.isFinite(aimRangeScale)) {
                        aimRangeScale = 1.0;   // boost can never poison aim
                    }

                    // The aim is always computed when there is a LIVE target,
                    // even disarmed, so the Aim line keeps showing live
                    // numbers. With no target the turn command is exactly
                    // zero, so the robot stops rotating instead of chasing a
                    // tag that is no longer there.
                    if (live && chosen != null) {
                        turn = aimTurn(chosen, now);
                    } else {
                        // No target: forget the learned rate so the next
                        // acquire starts from rest instead of inheriting a
                        // stale lead, and drop any half-finished fine pulse.
                        aimRateValid = false;
                        pulseUntilMs = 0;
                    }
                } catch (RuntimeException e) {
                    // Keep driving. The aim is abandoned so the right stick
                    // can turn the robot, and the reason is shown on screen
                    // instead of the robot just sitting there.
                    recordFault(e);
                    faulted = true;
                    raw = null;
                    targets = new ArrayList<>();
                    chosen = null;
                    turn = 0.0;
                    shooterRangeM = -1.0;
                }
                aimFault = faulted;

                // Mechanism is independent of camera/aim. Even if targeting
                // throws, intake/feed/shooter keep their commanded state and
                // shooter range simply falls back to its base velocity.
                try {
                    updateShooter(now, shooterRangeM);
                } catch (RuntimeException e) {
                    recordFault(e);
                }

                // ---- 3. drive, unconditionally -----------------------------
                // Sticks are read here, AFTER the arm button has been handled,
                // and driveStep() is called no matter what happened above.
                // This is the promise of the whole mode: the left stick always
                // reaches the wheels, in the grid frame when armed.
                try {
                    if (!driveReady) {
                        retryDrive();       // self-heal a failed INIT lookup
                    }
                    if (!sticksRead) {
                        readSticks(now);    // never drive on a stale stick
                    }
                    driveStep(turn);
                } catch (RuntimeException e) {
                    // A failed write may have left some wheels driving; stop
                    // them. Stopping can itself fail on the faulted hub, but
                    // it must not mask the original problem.
                    driveError = "drive fault: " + describe(e);
                    System.out.println("[Target] " + driveError);
                    recordFault(e);
                    try {
                        stopDrive();
                    } catch (RuntimeException stopFailed) {
                        System.out.println("[Target] stopDrive failed: "
                                + describe(stopFailed));
                    }
                }

                // The screen is the slow part; the motors are not. Refresh it
                // at 25 Hz and let the control loop keep its own pace. A
                // telemetry fault must not take the drivetrain down with it.
                if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
                    lastTelemetryMs = now;
                    try {
                        show(raw, targets, chosen, turn, driveYawCmd);
                        log(raw, targets, chosen, turn, driveYawCmd, now);
                        telemetry.update();
                    } catch (RuntimeException e) {
                        recordFault(e);
                    }
                }

                // Yield so the Limelight poll thread and the IMU keep their
                // slice; without this the loop can spin and starve them.
                sleep(LOOP_SLEEP_MS);
            }
        } finally {
            // Shutdown, in the safest order, each step independent: nothing
            // that fails on the way out may skip stopping something else.
            try {
                stopShooter();      // stop mechanisms first
            } catch (RuntimeException e) {
                // stopShooter guards each device itself; this only catches an
                // unexpected failure. Never hide it, but never let it skip
                // the drivetrain stop below either.
                System.out.println("[Target] stopShooter failed: " + describe(e));
            }
            try {
                stopDrive();        // stop the wheels
            } catch (RuntimeException ignored) { }
            try {
                stopLimelight();    // release the camera last
            } catch (RuntimeException ignored) { }
        }
    }

    // ---------------------------------------------------------------------
    // Limelight connection
    // ---------------------------------------------------------------------

    private void initLimelight() {
        // 1) Normal path: the Limelight is in the robot configuration.
        for (String name : LIMELIGHT_NAMES) {
            try {
                Limelight3A found = hardwareMap.tryGet(Limelight3A.class, name);
                if (found != null) {
                    limelight = found;
                    limelightSource = "robot config \"" + name + "\"";
                    break;
                }
            } catch (RuntimeException ignored) {
                // Wrong type or not present; try the next name.
            }
        }

        // 2) Any Limelight3A in the configuration, whatever it is called.
        if (limelight == null) {
            try {
                List<Limelight3A> all = hardwareMap.getAll(Limelight3A.class);
                if (all != null && !all.isEmpty()) {
                    limelight = all.get(0);
                    limelightSource = "robot config (auto-found)";
                }
            } catch (RuntimeException ignored) {
                // Fall through to the direct connection.
            }
        }

        // 3) Direct connection for configurations that do not list it yet.
        if (limelight == null) {
            limelight = connectDirectLimelight();
        }

        if (limelight == null) {
            limelightReady = false;
            if (limelightError.isEmpty()) {
                limelightError = "No Limelight3A found (config or direct)";
            }
            return;
        }

        try {
            limelight.setPollRateHz(POLL_RATE_HZ);
            limelight.pipelineSwitch(pipeline);
            limelight.start();      // getLatestResult() is empty until this runs
            limelightReady = true;
        } catch (RuntimeException e) {
            limelightError = "Start failed: " + describe(e);
            limelightReady = false;
        }
    }

    /**
     * Creates a Limelight3A without using the robot configuration, over the
     * hub's Ethernet-over-USB interface. Reflection keeps this file compiling
     * on SDK versions that do not expose the internal serial-number class.
     */
    private Limelight3A connectDirectLimelight() {
        String localIp = null;
        String ifaceName = null;

        try {
            Enumeration<NetworkInterface> interfaces = NetworkInterface.getNetworkInterfaces();
            while (interfaces.hasMoreElements()) {
                NetworkInterface ni = interfaces.nextElement();
                if (!ni.isUp() || ni.isLoopback()) {
                    continue;
                }
                for (InterfaceAddress ia : ni.getInterfaceAddresses()) {
                    InetAddress address = ia.getAddress();
                    if (address instanceof Inet4Address) {
                        String ip = address.getHostAddress();
                        if (ip.startsWith(LIMELIGHT_SUBNET_PREFIX) && !ip.equals(LIMELIGHT_IP)) {
                            localIp = ip;
                            ifaceName = ni.getName();
                        }
                    }
                }
            }
        } catch (Exception e) {
            limelightError = "Network scan failed: " + e.getMessage();
            return null;
        }

        if (localIp == null) {
            limelightError = "Limelight not on " + LIMELIGHT_SUBNET_PREFIX
                    + "x.x; check the USB cable";
            return null;
        }

        try {
            Class<?> serialClass = Class.forName(
                    "org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber");
            Object serial = serialClass
                    .getMethod("fromIpAddress", String.class, String.class)
                    .invoke(null, localIp, ifaceName);

            Constructor<Limelight3A> ctor = Limelight3A.class.getConstructor(
                    SerialNumber.class, String.class, InetAddress.class);
            Limelight3A direct = ctor.newInstance(
                    serial, LIMELIGHT_OBJECT_NAME, InetAddress.getByName(LIMELIGHT_IP));

            limelightSource = "direct " + ifaceName + " " + localIp + " -> " + LIMELIGHT_IP;
            return direct;
        } catch (Throwable t) {
            limelightError = "Direct connect failed: " + describe(t);
            return null;
        }
    }

    private void stopLimelight() {
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (RuntimeException ignored) {
                // Nothing useful to do while shutting down.
            }
        }
    }

    private static String describe(Throwable t) {
        String message = t.getMessage();
        return t.getClass().getSimpleName() + (message == null ? "" : ": " + message);
    }

    // ---------------------------------------------------------------------
    // Drivetrain
    // ---------------------------------------------------------------------

    /**
     * Finds the four drive motors by candidate name and sets them up.
     *
     * <p>A missing motor is not fatal: the camera half of this OpMode is
     * useful on its own, so the failure is recorded and the drive is simply
     * never touched.
     */
    private void initDrive() {
        leftFront  = findMotor(LEFT_FRONT_NAMES);
        leftRear   = findMotor(LEFT_REAR_NAMES);
        rightFront = findMotor(RIGHT_FRONT_NAMES);
        rightRear  = findMotor(RIGHT_REAR_NAMES);

        // Last resort: NONE of the known names matched at all. If, after
        // removing anything whose name says it is not a drive wheel (intake,
        // shooter, feed, ...), EXACTLY four motors remain in the
        // configuration, bind them to the four wheels. Order can only be a
        // guess, so it is printed and shown; at least the robot can move, and
        // then the wheels can be renamed in the config.
        if (leftFront == null && leftRear == null
                && rightFront == null && rightRear == null) {
            bindDriveByElimination();
        }

        if (leftFront == null || leftRear == null
                || rightFront == null || rightRear == null) {
            driveReady = false;
            driveError = "missing " + missingMotors();
            return;
        }
        // The left side is mounted mirrored, so it runs REVERSE. This matches
        // the stock mecanum configuration and "Limelight: Test"; if a robot
        // pivots the wrong way, these four lines are the place to look.
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightRear.setDirection(DcMotorSimple.Direction.FORWARD);

        // BRAKE, not FLOAT: a pivot that coasts past the deadband is exactly
        // the overshoot the fine-zone pulses are there to avoid.
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // DUTY-CYCLE driving, explicitly. If anything earlier left a port in
        // RUN_USING_ENCODER or STOP_AND_RESET_ENCODER, setPower would mean
        // velocity or nothing. Zero power first, because a mode change
        // re-applies the previously commanded power.
        DcMotor[] wheels = { leftFront, leftRear, rightFront, rightRear };
        for (DcMotor wheel : wheels) {
            wheel.setPower(0.0);
            wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        stopDrive();
        driveReady = true;
    }

    /**
     * Binds the four wheels by elimination when no known name matched.
     * Conservative on purpose: it only fires when NOTHING else did, and only
     * when exactly four motors in the configuration are not otherwise named
     * for a non-drive job. The wheel-to-name order is only a guess (alphabetic
     * here) and is printed loudly for verification.
     */
    private void bindDriveByElimination() {
        List<String> pool = new ArrayList<>();
        try {
            SortedSet<String> all = hardwareMap.getAllNames(DcMotor.class);
            if (all != null) {
                pool.addAll(all);
            }
        } catch (RuntimeException ignored) {
            return;
        }

        List<String> remaining = new ArrayList<>();
        for (String name : pool) {
            if (name == null) {
                continue;
            }
            if (nameMatchesAny(name, INTAKE_NAMES)
                    || nameMatchesAny(name, SHOOTER_NAMES)
                    || nameMatchesAny(name, FEED_NAMES)
                    || nameMatchesAny(name, INTAKE_L_NAMES)     // servo names will not match; harmless
                    || nameMatchesAny(name, new String[] {
                            "intakeMotor", "shooterMotor", "feedMotor",
                            "flywheel", "shooterWheel", "launcher" })) {
                continue;               // named as a non-drive job; leave it out
            }
            remaining.add(name);
        }

        if (remaining.size() != 4) {
            return;
        }

        leftFront  = tryMotor(remaining.get(0));
        leftRear   = tryMotor(remaining.get(1));
        rightFront = tryMotor(remaining.get(2));
        rightRear  = tryMotor(remaining.get(3));
        driveBoundByElimination = true;

        System.out.println("[Target] DRIVE BOUND BY ELIMINATION (order is a GUESS, verify):"
                + " leftFront=" + remaining.get(0)
                + " leftRear=" + remaining.get(1)
                + " rightFront=" + remaining.get(2)
                + " rightRear=" + remaining.get(3));
    }

    private static boolean nameMatchesAny(String name, String[] candidates) {
        for (String candidate : candidates) {
            if (nameMatches(name, candidate)) {
                return true;
            }
        }
        return false;
    }

    /** First name in the list that exists in the configuration, or null. */
    private DcMotor findMotor(String[] names) {
        for (String name : names) {
            DcMotor motor = tryMotor(name);
            if (motor != null) {
                return motor;
            }
        }
        // Second pass, loose match. A configuration can spell the same name
        // with different capitals ("LeftFront"), extra separators
        // ("left_front", "left-front"), or padded spaces, and the strict
        // lookup above would then miss it and leave the drivetrain unbuilt --
        // which reads on the field as "the robot will not move at all".
        try {
            SortedSet<String> all = hardwareMap.getAllNames(DcMotor.class);
            if (all != null) {
                for (String configured : all) {
                    for (String name : names) {
                        if (nameMatches(configured, name)) {
                            DcMotor motor = tryMotor(configured);
                            if (motor != null) {
                                return motor;
                            }
                        }
                    }
                }
            }
        } catch (RuntimeException ignored) {
            // The map is unreadable; the strict pass is all we have.
        }
        return null;
    }

    /**
     * Loose name match: case, separators ("_", "-", space, ".") and nothing
     * else are ignored. "Left_Front", "left-front" and "leftFront" are the
     * same device.
     */
    private static boolean nameMatches(String a, String b) {
        return normalizedName(a).equals(normalizedName(b));
    }

    private static String normalizedName(String name) {
        if (name == null) {
            return "";
        }
        StringBuilder out = new StringBuilder(name.length());
        for (int i = 0; i < name.length(); i++) {
            char c = Character.toLowerCase(name.charAt(i));
            if (Character.isLetterOrDigit(c)) {
                out.append(c);
            }
        }
        return out.toString();
    }

    private DcMotor tryMotor(String name) {
        try {
            return hardwareMap.tryGet(DcMotor.class, name);
        } catch (RuntimeException ignored) {
            return null;
        }
    }

    /**
     * Same as findMotor, but as a DcMotorEx so the SDK velocity control is
     * available. A Lynx motor is always a DcMotorEx underneath.
     */
    private DcMotorEx findMotorEx(String[] names) {
        for (String name : names) {
            try {
                DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
                if (motor != null) {
                    return motor;
                }
            } catch (RuntimeException ignored) {
                // Wrong type or not present; try the next name.
            }
        }
        return null;
    }

    /** First name in the list that resolves to a CRServo, or null. */
    private CRServo findCRServo(String[] names) {
        for (String name : names) {
            try {
                CRServo servo = hardwareMap.tryGet(CRServo.class, name);
                if (servo != null) {
                    return servo;
                }
            } catch (RuntimeException ignored) {
                // Wrong type or not present; try the next name.
            }
        }
        return null;
    }

    /** First name in the list that resolves to a Servo, or null. */
    private Servo findServo(String[] names) {
        for (String name : names) {
            try {
                Servo servo = hardwareMap.tryGet(Servo.class, name);
                if (servo != null) {
                    return servo;
                }
            } catch (RuntimeException ignored) {
                // Wrong type or not present; try the next name.
            }
        }
        return null;
    }

    /** "leftFront, rightRear" -- the ones that could not be found. */
    private String missingMotors() {
        StringBuilder sb = new StringBuilder();
        appendMissing(sb, "leftFront", leftFront);
        appendMissing(sb, "leftRear", leftRear);
        appendMissing(sb, "rightFront", rightFront);
        appendMissing(sb, "rightRear", rightRear);
        return sb.toString();
    }

    private static void appendMissing(StringBuilder sb, String name, DcMotor motor) {
        if (motor != null) {
            return;
        }
        if (sb.length() > 0) {
            sb.append(", ");
        }
        sb.append(name);
    }

    /**
     * Every DcMotor name in the robot configuration, sorted, or "none".
     *
     * <p>Printed only when the drive could not be built, because that is the
     * one case where "which motors does the hub actually see?" is the whole
     * question. It reports the names in the configuration, not the names this
     * file looks for, so a spelling difference is immediately obvious.
     */
    private String configuredMotorNames() {
        try {
            SortedSet<String> names = hardwareMap.getAllNames(DcMotor.class);
            if (names == null || names.isEmpty()) {
                return "none";
            }
            StringBuilder sb = new StringBuilder();
            for (String name : names) {
                if (sb.length() > 0) {
                    sb.append(", ");
                }
                sb.append(name);
            }
            return sb.toString();
        } catch (RuntimeException e) {
            return "unreadable (" + describe(e) + ")";
        }
    }

    /**
     * Finds every configured DcMotor that is NOT one of the four drive motors.
     *
     * <p>This is discovery only: nothing found here is powered. It exists so
     * the shooter / intake motors are known by name without this file
     * hard-coding them, which keeps it portable between robots.
     *
     * <p>"Configured" is the important word. A Lynx module cannot tell whether
     * a motor is physically plugged in, so a name that appears here is one the
     * robot configuration declares, not a promise that the motor is wired.
     */
    private void initAuxMotors() {
        List<String> names = new ArrayList<>();
        try {
            SortedSet<String> all = hardwareMap.getAllNames(DcMotor.class);
            if (all != null) {
                for (String name : all) {
                    if (!isDriveMotor(name)) {
                        names.add(name);
                    }
                }
            }
        } catch (RuntimeException e) {
            auxMotorSummary = "unreadable (" + describe(e) + ")";
            System.out.println("[Target] aux motors: " + auxMotorSummary);
            return;
        }

        StringBuilder sb = new StringBuilder();
        for (String name : names) {
            if (sb.length() > 0) {
                sb.append(", ");
            }
            sb.append(name);
        }
        auxMotorSummary = sb.length() == 0 ? "none" : sb.toString();
        System.out.println("[Target] aux motors: " + auxMotorSummary);
    }

    /** True when this configuration name belongs to one of the drive motors. */
    private boolean isDriveMotor(String name) {
        return sameDevice(name, leftFront)
                || sameDevice(name, leftRear)
                || sameDevice(name, rightFront)
                || sameDevice(name, rightRear);
    }

    private static boolean sameDevice(String name, DcMotor motor) {
        return motor != null && name != null && name.equals(motor.getDeviceName());
    }

    // ---------------------------------------------------------------------
    // Shooter mechanism
    // ---------------------------------------------------------------------
    //
    // Manual switches, mirroring the match OpMode pidShooter:
    //
    //   X   flywheel on                           A   flywheel off
    //   Y   floor intake on                        B   floor intake off
    //   LB  feed wheel toggle
    //
    // The blocker servo is no longer driven (it is parked closed at init), and
    // RB is the aim button, not a mechanism button.
    //
    // Each switch is an edge, so holding a button does not re-trigger it, and
    // the level states are re-applied every loop. Nothing is automatic: this is
    // the same sequence the drivers already know.

    /**
     * Finds the shooter mechanism by candidate name and parks it.
     *
     * <p>A missing device is not fatal: the line on screen says which ones were
     * found, and every write is null-checked.
     */
    private void initShooter() {
        intakeMotor  = findMotor(INTAKE_NAMES);
        shooterMotor = findMotorEx(SHOOTER_NAMES);
        feedMotor    = findMotor(FEED_NAMES);
        intakeServoL = findCRServo(INTAKE_L_NAMES);
        intakeServoR = findCRServo(INTAKE_R_NAMES);
        blocker      = findServo(BLOCKER_NAMES);

        // Directions. If one of these runs the wrong way, flip its line.
        if (intakeMotor != null) {
            intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotor.setPower(0.0);
        }
        if (shooterMotor != null) {
            shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            // BRAKE, exactly as pidShooter: stopping the flywheel is meant to
            // stop it. Flip to FLOAT here if you would rather it coasted.
            shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Exactly the proven pidShooter setup: encoder mode + velocity
            // PIDF, so setVelocity() below is a speed, not a power.
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooterMotor.setVelocityPIDFCoefficients(
                    SHOOTER_PID_P, SHOOTER_PID_I, SHOOTER_PID_D, SHOOTER_PID_F);
            shooterMotor.setVelocity(0.0);
        }
        if (feedMotor != null) {
            feedMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            feedMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            feedMotor.setPower(0.0);
        }
        setPower(intakeServoL, 0.0);
        setPower(intakeServoR, 0.0);

        if (blocker != null) {
            blocker.setDirection(Servo.Direction.REVERSE);
            blocker.setPosition(BLOCKER_CLOSED);
        }
        blockerOpen = false;
        blockerCmd = BLOCKER_CLOSED;

        shooterOn = false;
        intakeOn = false;
        feedOn = false;
        shooterRpm = 0.0;
        shooterTicks = 0.0;
        // Nothing is commanded at INIT, so the "target" readout is zero too.
        shooterTargetTicks = 0.0;
        System.out.println(String.format(
                "[Target] shooter: intake=%s shooter=%s feed=%s "
                        + "servos=%s/%s blocker=%s",
                nameOf(intakeMotor), nameOf(shooterMotor), nameOf(feedMotor),
                nameOf(intakeServoL), nameOf(intakeServoR),
                blocker == null ? "missing" : blocker.getDeviceName()));
    }

    private static String nameOf(DcMotor motor) {
        return motor == null ? "missing" : motor.getDeviceName();
    }

    private static String nameOf(CRServo servo) {
        return servo == null ? "missing" : servo.getDeviceName();
    }

    /**
     * Makes the hardware match the switch states.
     *
     * <p>The buttons themselves are edge-detected in handleButtons(), which
     * runs even when the camera is down. This method only writes, every loop,
     * so a device that missed a command is corrected on the next one.
     */
    private void updateShooter(long now, double rangeM) {
        // Flywheel: a velocity target while on, zero while off. Valid tag range
        // scales velocity upward with distance; no tag/range uses base speed.
        double targetTicksPerSecond = shooterTargetVelocityForRange(rangeM);
        // Telemetry reports the COMMANDED target, not the distance-based
        // number that would be used if it were on. Off means zero.
        shooterTargetTicks = shooterOn ? targetTicksPerSecond : 0.0;
        if (shooterMotor != null) {
            if (shooterOn) {
                shooterMotor.setVelocity(targetTicksPerSecond);
            } else {
                // Off: write zero both ways. setVelocity(0) clears the
                // velocity target; setPower(0) writes zero output as well, so
                // no stale target can keep the flywheel running.
                shooterMotor.setVelocity(0.0);
                shooterMotor.setPower(0.0);
            }
        }

        // Floor intake and its two CR servos, same signs as pidShooter.
        setPower(intakeMotor, intakeOn ? INTAKE_POWER : 0.0);
        setPower(intakeServoL, intakeOn ? 1.0 : 0.0);
        setPower(intakeServoR, intakeOn ? -1.0 : 0.0);

        // Feed wheel: half power while toggled on.
        setPower(feedMotor, feedOn ? FEED_POWER : 0.0);

        // Blocker: only written when the commanded position actually changes.
        // A servo write is a USB round trip, not a free variable.
        double blockerPos = blockerOpen ? BLOCKER_OPEN : BLOCKER_CLOSED;
        if (blocker != null && blockerPos != blockerCmd) {
            blocker.setPosition(blockerPos);
            blockerCmd = blockerPos;
        }

        updateShooterSpeed();
    }

    /**
     * Reads the flywheel speed straight from the motor controller.
     *
     * <p>getVelocity() is already ticks per second and already smoothed by the
     * controller, so there is no sampling window to manage here. RPM is only
     * for the screen.
     */
    private void updateShooterSpeed() {
        if (shooterMotor == null) {
            shooterTicks = 0.0;
            shooterRpm = 0.0;
            return;
        }
        try {
            shooterTicks = Math.abs(shooterMotor.getVelocity());
            shooterRpm = shooterTicks * 60.0
                    / (SHOOTER_COUNTS_PER_REV * SHOOTER_GEAR_RATIO);
        } catch (RuntimeException e) {
            shooterTicks = 0.0;
            shooterRpm = 0.0;
        }
    }

    /**
     * Best-effort shutdown of every mechanism device.
     *
     * <p>The logical switch states are cleared FIRST, so even if a hardware
     * call below fails there is nothing left that believes the mechanism is
     * commanded on. The flywheel is stopped first (it stores the most energy),
     * then the floor intake, the feed wheel and the two CR servos. Each write
     * has its own try/catch: a failure on one device can never skip the rest,
     * and the failure is logged instead of being swallowed.
     *
     * <p>This is best-effort, not a guarantee: if a hub or a motor controller
     * refuses the command, the code cannot physically stop that device. The
     * BRAKE zero-power behavior is re-asserted here so a zero command is a
     * braking zero, never a coasting FLOAT.
     */
    private void stopShooter() {
        // Logical state first: no later update can re-apply an "on" target.
        shooterOn = false;
        intakeOn = false;
        feedOn = false;
        blockerOpen = false;

        stopFlywheel();                                 // shooter first
        stopMotor(intakeMotor, "intake");
        stopMotor(feedMotor, "shooterIntake/feed");
        stopServo(intakeServoL, "intakeServoL");
        stopServo(intakeServoR, "intakeServoR");

        if (blocker != null) {
            try {
                blocker.setPosition(BLOCKER_CLOSED);
            } catch (RuntimeException e) {
                logStopFailure("blocker.setPosition(closed)", e);
            }
        }
        blockerCmd = BLOCKER_CLOSED;

        shooterTicks = 0.0;
        shooterRpm = 0.0;
        shooterTargetTicks = 0.0;
    }

    /** DcMotorEx flywheel: BRAKE plus an explicit zero velocity AND power. */
    private void stopFlywheel() {
        if (shooterMotor == null) {
            return;
        }
        try {
            shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (RuntimeException e) {
            logStopFailure("shooter.setZeroPowerBehavior(BRAKE)", e);
        }
        try {
            shooterMotor.setVelocity(0.0);
        } catch (RuntimeException e) {
            logStopFailure("shooter.setVelocity(0)", e);
        }
        try {
            shooterMotor.setPower(0.0);
        } catch (RuntimeException e) {
            logStopFailure("shooter.setPower(0)", e);
        }
    }

    /** Plain DcMotor: BRAKE plus an explicit zero power. */
    private void stopMotor(DcMotor motor, String label) {
        if (motor == null) {
            return;
        }
        try {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (RuntimeException e) {
            logStopFailure(label + ".setZeroPowerBehavior(BRAKE)", e);
        }
        try {
            motor.setPower(0.0);
        } catch (RuntimeException e) {
            logStopFailure(label + ".setPower(0)", e);
        }
    }

    /** CR servos have no brake, so zero power is the only stop they have. */
    private void stopServo(CRServo servo, String label) {
        if (servo == null) {
            return;
        }
        try {
            servo.setPower(0.0);
        } catch (RuntimeException e) {
            logStopFailure(label + ".setPower(0)", e);
        }
    }

    private static void logStopFailure(String call, RuntimeException e) {
        System.out.println("[Target] STOP FAILED " + call + ": " + describe(e));
    }

    private static void setPower(DcMotor motor, double power) {
        if (motor != null) {
            motor.setPower(power);
        }
    }

    private static void setPower(CRServo servo, double power) {
        if (servo != null) {
            servo.setPower(power);
        }
    }

    // ---------------------------------------------------------------------
    // Driving
    // ---------------------------------------------------------------------
    //
    // Two personalities, selected by RB (hold to arm):
    //
    //   DISARMED  ordinary mecanum driving. The left stick translates in the
    //             robot's own frame and the right stick rotates. This is the
    //             "normal driving" mode, and it is where the OpMode starts.
    //
    //   ARMED     aim + grid. The left stick still translates, but in a FIXED
    //             field frame captured the instant RB was pressed, so the
    //             robot's heading stops mattering to the sticks: push forward
    //             and it drives the same compass direction no matter which way
    //             the chassis is facing. While a tag is in view the AprilTag
    //             aim owns rotation; with no tag in view the right stick
    //             rotates again, so the driver can turn to find one.
    //
    // Either way the stick DIRECTION is snapped onto the nearest of the eight
    // 45 deg spokes when it is within SNAP_WINDOW_DEG. That is what turns a
    // held "89 deg" into exactly 90 deg, which removes the slow sideways drift
    // you get from holding a stick just off the axis.

    /**
     * Reads the left stick once per loop, snaps its direction, and updates the
     * idle timer that allows the faster aim when the robot is parked.
     *
     * <p>Called before aimTurn() because the aim's power cap depends on
     * whether the robot has been sitting still.
     */
    private void readSticks(long now) {
        double rawX = gamepad1.left_stick_x;
        double rawY = -gamepad1.left_stick_y;          // stick up = +axial
        double[] snapped = snapStick(rawX, rawY);

        stickLateral = snapped[0];
        stickAxial   = snapped[1];
        stickMag     = Math.hypot(stickLateral, stickAxial);

        stickAngleDeg    = stickMag > 0.0
                ? Math.toDegrees(Math.atan2(stickLateral, stickAxial)) : 0.0;
        stickRawAngleDeg = Math.hypot(rawX, rawY) > 0.0
                ? Math.toDegrees(Math.atan2(rawX, rawY)) : 0.0;
        stickSnapped     = stickMag > 0.0
                && (Math.abs(stickLateral - rawX) > 1e-9
                || Math.abs(stickAxial - rawY) > 1e-9);

        // "Moving" means the stick is actually out of its deadzone. A snapped
        // zero does not count, so the robot is allowed to settle and then use
        // the faster aim.
        if (stickMag > STICK_DEADZONE) {
            lastMoveMs = now;
        }
        idleBoost = turnEnabled && (now - lastMoveMs) >= IDLE_BOOST_MS;

        // Remember where the robot points while it is NOT aiming. Arming then
        // anchors the grid to this heading -- the place it was last facing --
        // instead of a sample taken after the aim has had a chance to move.
        // A read that failed is not a real heading; keep the last good value
        // instead of poisoning the grid anchor.
        if (!turnEnabled && imuReady) {
            double h = imuYawDeg();
            if (lastImuReadOk && Double.isFinite(h)) {
                lastDisarmedHeadingDeg = h;
                lastHeadingValid = true;
            }
        }
    }

    /**
     * Snaps a stick vector onto the nearest of the eight 45 deg spokes.
     *
     * <p>0 deg is forward, +90 deg is right, so the angle is
     * {@code atan2(lateral, axial)}. Only the DIRECTION is snapped; the
     * magnitude is preserved, so speed control is unchanged. Anything further
     * than SNAP_WINDOW_DEG from a spoke is returned untouched.
     *
     * @return {@code {lateral, axial}} in the same units as the stick
     */
    private static double[] snapStick(double lateral, double axial) {
        double magnitude = Math.hypot(lateral, axial);
        if (magnitude < STICK_DEADZONE) {
            return new double[] { 0.0, 0.0 };
        }

        double angleDeg = Math.toDegrees(Math.atan2(lateral, axial));
        long steps = Math.round(angleDeg / 45.0);      // nearest 45 deg spoke
        double snappedDeg = steps * 45.0;

        double diff = Math.abs(angleDeg - snappedDeg);
        if (diff > 180.0) {
            diff = 360.0 - diff;                       // wrap over the seam
        }
        if (diff > SNAP_WINDOW_DEG) {
            return new double[] { lateral, axial };
        }

        double radians = Math.toRadians(snappedDeg);
        return new double[] { magnitude * Math.sin(radians),
                magnitude * Math.cos(radians) };
    }

    /**
     * Puts this frame's translation and rotation on the wheels.
     *
     * <p>This is the ONLY place the drive motors are written during normal
     * running, so "why did it move?" always has one answer. Translation always
     * comes from the sticks; rotation comes from the aim only while armed AND a
     * tag is in the current frame. Otherwise the right stick rotates.
     *
     * @param aimTurn the aim command, positive = clockwise (0 when no target)
     */
    private void driveStep(double aimTurn) {
        if (!driveReady) {
            driveYawCmd = 0.0;
            driveAxialCmd = 0.0;
            driveLateralCmd = 0.0;
            wheelFl = 0.0;
            wheelFr = 0.0;
            wheelBl = 0.0;
            wheelBr = 0.0;
            return;
        }

        double axial   = stickAxial;
        double lateral = stickLateral;

        // Armed: rotate the stick vector out of the fixed grid frame and into
        // the robot's current frame, so the sticks mean compass directions.
        // h is CCW-positive, so a robot turned left by h needs the command
        // turned right by h to stay on the same compass heading.
        //
        // TRANSLATION IS INDEPENDENT OF THE AIM. This block is the only thing
        // that ever changes axial/lateral, and it only ever rotates them -- the
        // magnitude is preserved. The aim only fills in `yaw` below, so being
        // armed, having a tag, or the aim being busy can never stop the robot
        // from translating. If the IMU is not usable the vector is left
        // robot-relative instead.
        if (turnEnabled && gridReady && imuReady) {
            double h = Math.toRadians(gridHeadingDeg());
            if (Double.isFinite(h)) {
                double c = Math.cos(h);
                double s = Math.sin(h);
                double a = axial * c - lateral * s;
                double l = axial * s + lateral * c;
                axial = a;
                lateral = l;
            }
        }

        // A bad stick or IMU reading must never turn into NaN wheel power.
        if (!Double.isFinite(axial)) {
            axial = 0.0;
        }
        if (!Double.isFinite(lateral)) {
            lateral = 0.0;
        }

        double yaw;
        if (turnEnabled && targetLive && !aimFault) {
            // Aim owns rotation while armed AND a tag is in the current frame.
            // Translating derates it: the harder the stick is pushed, the
            // smaller the aim's share, so the robot does not carve a curve
            // while the driver is trying to go straight. Once the stick has
            // been centred for IDLE_BOOST_MS the full parked cap is allowed
            // instead.
            double cap;
            if (idleBoost) {
                cap = TURN_MAX_POWER_IDLE;
            } else {
                double push = clamp(stickMag, 0.0, 1.0);
                cap = TURN_MAX_POWER * (1.0 - MOVE_AIM_DERATE * push);
            }
            // Range boost: scale the finished aim command by the multiplier
            // measured from the live pose this frame. Applied after the cap;
            // close tags turn faster, far tags return to 1.0x.
            yaw = clamp(aimTurn, -cap, cap) * aimRangeScale;
        } else {
            // Disarmed, OR armed with no tag in the current frame: the right
            // stick rotates. That second case is the whole point -- if the tag
            // is not in the frame, the driver turns to find it. Nothing rotates
            // the robot on its own.
            double raw = gamepad1.right_stick_x;
            yaw = Math.abs(raw) < STICK_DEADZONE ? 0.0 : raw;
        }
        if (!Double.isFinite(yaw)) {
            yaw = 0.0;
        }

        if (Math.abs(axial) < 1e-4 && Math.abs(lateral) < 1e-4
                && Math.abs(yaw) < 1e-4) {
            stopDrive();
            driveYawCmd = 0.0;
            driveAxialCmd = 0.0;
            driveLateralCmd = 0.0;
            return;
        }

        drive(axial, lateral, yaw);
        driveYawCmd = yaw;
        driveAxialCmd = axial;
        driveLateralCmd = lateral;
    }

    // ---------------------------------------------------------------------
    // IMU / grid frame
    // ---------------------------------------------------------------------

    /**
     * Brings up the Control Hub IMU. Failure is not fatal: armed mode then
     * falls back to robot-relative sticks and says so on the screen.
     */
    private void initImu() {
        imu = null;
        imuReady = false;
        imuError = "";
        try {
            imu = hardwareMap.tryGet(IMU.class, IMU_NAME);
            if (imu == null) {
                imuError = "no \"" + IMU_NAME + "\" in config";
                return;
            }
            boolean ok = imu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            // Only claim the IMU is usable when it actually calibrated. An
            // uncalibrated hub can report a frozen or non-finite yaw, and the
            // grid frame would then rotate every translation command by a
            // garbage heading -- which reads on the field as "the robot will
            // not move". Treat it as unavailable and drive robot-relative
            // instead; arming retries initImu() once.
            imuReady = ok;
            imuError = ok ? "" : "not calibrated yet";
        } catch (RuntimeException e) {
            imu = null;
            imuReady = false;
            imuError = describe(e);
        }
    }

    /** Current IMU yaw in degrees, CCW positive, or 0 when unavailable. */
    private double imuYawDeg() {
        if (!imuReady || imu == null) {
            lastImuReadOk = false;
            return 0.0;
        }
        try {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            lastImuReadOk = Double.isFinite(yaw);
            return yaw;
        } catch (RuntimeException e) {
            lastImuReadOk = false;
            imuError = describe(e);
            return 0.0;
        }
    }

    /**
     * Heading since RB was pressed, CCW positive, wrapped to +/-180.
     *
     * <p>Always returns a finite number: an IMU that has not produced a usable
     * yaw yet must not poison the stick vector, because NaN translation would
     * reach setPower() and the robot would appear completely dead.
     */
    private double gridHeadingDeg() {
        if (!gridReady || !imuReady) {
            return 0.0;
        }
        double zero = gridYawZeroDeg;
        double yaw = imuYawDeg();
        if (!Double.isFinite(zero) || !Double.isFinite(yaw)) {
            return 0.0;
        }
        return wrap180(yaw - zero);
    }

    /** One-line description of which frame the sticks are read in. */
    private String driveFrameLabel() {
        if (!turnEnabled) {
            return "robot";
        }
        if (!imuReady) {
            return "robot! " + imuError;
        }
        if (!gridReady) {
            return "robot! grid unset";
        }
        return imuError.isEmpty()
                ? String.format("grid  hdg %+.0f", gridHeadingDeg())
                : String.format("grid  hdg %+.0f  (%s)", gridHeadingDeg(), imuError);
    }

    private static double wrap180(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) {
            d -= 360.0;
        } else if (d < -180.0) {
            d += 360.0;
        }
        return d;
    }

    /**
     * Mecanum mixing. Positive yaw should rotate clockwise (to the robot's
     * right); yawSign is the one place that becomes motor commands.
     *
     * <p>Positive axial drives forward, positive lateral strafes right, and
     * the mixer scales everything down together when a combination would ask
     * for more than full power.
     */
    private void drive(double axial, double lateral, double yaw) {
        double y = yaw * yawSign;

        double fl = axial + lateral + y;
        double fr = axial - lateral - y;
        double bl = axial - lateral + y;
        double br = axial + lateral - y;

        // Never hand a NaN/Inf to a motor. One bad component used to be enough
        // to make all four wheels refuse to move, which looks exactly like a
        // dead drivetrain; drop the bad wheel instead.
        fl = finite(fl);
        fr = finite(fr);
        bl = finite(bl);
        br = finite(br);

        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }

        leftFront.setPower(fl);
        rightFront.setPower(fr);
        leftRear.setPower(bl);
        rightRear.setPower(br);

        // Remember what the wheels were told, for the "Wheels" telemetry line.
        wheelFl = fl;
        wheelFr = fr;
        wheelBl = bl;
        wheelBr = br;
    }

    private static double finite(double value) {
        return Double.isFinite(value) ? value : 0.0;
    }

    private void stopDrive() {
        if (leftFront != null) {
            leftFront.setPower(0.0);
        }
        if (leftRear != null) {
            leftRear.setPower(0.0);
        }
        if (rightFront != null) {
            rightFront.setPower(0.0);
        }
        if (rightRear != null) {
            rightRear.setPower(0.0);
        }
        wheelFl = 0.0;
        wheelFr = 0.0;
        wheelBl = 0.0;
        wheelBr = 0.0;
    }

    // ---------------------------------------------------------------------
    // Polling
    // ---------------------------------------------------------------------

    private LLResult poll() {
        if (!limelightReady) {
            return null;
        }
        try {
            return limelight.getLatestResult();
        } catch (RuntimeException e) {
            limelightError = "Poll failed: " + describe(e);
            return null;
        }
    }

    /** getStatus() is an HTTP call, so keep a short-lived copy of it. */
    private LLStatus cachedStatus() {
        if (limelight == null || !limelightReady) {
            return null;
        }
        long now = System.currentTimeMillis();
        if (!cachedStatusValid || now - cachedStatusMs > STATUS_REFRESH_MS) {
            try {
                cachedStatus = limelight.getStatus();
            } catch (RuntimeException e) {
                // The status call is a convenience; it must never take the
                // screen (or the robot) down. Keep whatever we last had.
                System.out.println("[Target] status failed: " + describe(e));
                cachedStatus = null;
                cachedStatusValid = false;
                return null;
            }
            cachedStatusMs = now;
            cachedStatusValid = cachedStatus != null;
        }
        return cachedStatus;
    }

    // ---------------------------------------------------------------------
    // Turning the raw result into LLTarget objects
    // ---------------------------------------------------------------------

    /**
     * One entry per AprilTag in this frame that passes the ID gate, or an
     * empty list.
     *
     * <p>An "invalid" result is not an error: it just means the pipeline found
     * nothing this time, which is normal when no tag is in view.
     *
     * <p>The gate is a parameter rather than a field read so this method stays
     * pure and reusable: pass -1 for "any tag", or an ID to keep only that one.
     * A tag that fails the gate is dropped here, before ordering, so a
     * strategy never needs to know the gate exists.
     *
     * @param raw    the SDK result for this frame, possibly null
     * @param idGate -1 for any tag, otherwise the only allowed tag ID
     */
    /** Lowest tag ID for the active alliance. */
    private int teamMin() {
        return teamRed ? TEAM_RED_MIN : TEAM_BLUE_MIN;
    }

    /** Highest tag ID for the active alliance. */
    private int teamMax() {
        return teamRed ? TEAM_RED_MAX : TEAM_BLUE_MAX;
    }

    /**
     * The live camera mount yaw correction, in degrees.
     *
     * <p>This is one number shared by every tag and both alliances: it models
     * how far the Limelight is twisted on its bracket, not anything about the
     * target. Positive means "camera twisted right, robot settles left, so aim
     * further right".
     */
    private double cameraYawDeg() {
        return cameraMountYawDeg;
    }

    /** Nudges the camera mount yaw and logs the new value. */
    private void adjustAimTrim(double delta) {
        cameraMountYawDeg = clamp(cameraMountYawDeg + delta,
                -AIM_TRIM_LIMIT_DEG, AIM_TRIM_LIMIT_DEG);
        System.out.println(String.format(
                "[Target] camera mount yaw %+.1f deg", cameraMountYawDeg));
    }

    /** "RED" or "BLUE", for telemetry and the log. */
    private String teamName() {
        return teamRed ? "RED" : "BLUE";
    }

    private static List<LLTarget> buildTargets(LLResult raw, int idGate,
                                               int idMin, int idMax) {
        List<LLTarget> out = new ArrayList<>();
        if (raw == null || !raw.isValid()
                || raw.getStaleness() > MAX_RESULT_AGE_MS) {
            return out;                 // a stale frame counts as no target
        }
        List<LLResultTypes.FiducialResult> tags = raw.getFiducialResults();
        if (tags == null) {
            return out;
        }

        for (LLResultTypes.FiducialResult tag : tags) {
            LLTarget t = new LLTarget();
            t.id         = tag.getFiducialId();
            if (t.id < idMin || t.id > idMax) {
                continue;               // not this alliance's tag
            }
            if (idGate >= 0 && t.id != idGate) {
                continue;               // gated out: not a candidate
            }
            t.label      = nullToDash(tag.getFamily()) + " #" + t.id;
            t.tx         = tag.getTargetXDegrees();
            t.txnc       = tag.getTargetXDegreesNoCrosshair();
            t.ty         = tag.getTargetYDegrees();
            t.tync       = tag.getTargetYDegreesNoCrosshair();
            t.area       = tag.getTargetArea();
            t.rangeM     = tagRangeM(tag);
            t.tagYawDeg  = tagYawDeg(tag);
            t.facingDeg  = tagFacingDeg(tag);
            t.stalenessMs = raw.getStaleness();
            out.add(t);
        }
        return out;
    }

    /**
     * Range to the tag from the Limelight's own pose solve, in metres.
     *
     * <p>AprilTag pipelines solve the full 6-DoF pose, so this is far better
     * than any area-based guess. Camera space is +x right, +y down, +z
     * forward, so the straight-line distance is hypot(x, z).
     *
     * @return the range, or a negative value if there is no pose solve.
     */
    private static double tagRangeM(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null || pose.getPosition() == null) {
            return -1.0;
        }
        Position p = pose.getPosition().toUnit(DistanceUnit.METER);
        return Math.hypot(p.x, p.z);
    }

    /** The tag's yaw in camera space, degrees, or NaN without a pose. */
    private static double tagYawDeg(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null || pose.getOrientation() == null) {
            return Double.NaN;
        }
        return pose.getOrientation().getYaw(AngleUnit.DEGREES);
    }

    /**
     * How far the tag is from facing the camera: 0 = front on, 180 = back.
     *
     * <p>The field tags point outward, so a tag presenting its face reads a
     * camera-space yaw of about +/-{@link #TAG_FACE_ON_YAW_DEG}. Comparing the
     * yaw against that reference gives a clean "is this tag looking at us"
     * number without needing the full rotation matrix.
     *
     * @return the facing error in degrees, or NaN without a pose
     */
    private static double tagFacingDeg(LLResultTypes.FiducialResult tag) {
        double yaw = tagYawDeg(tag);
        if (Double.isNaN(yaw)) {
            return Double.NaN;
        }
        // |yaw| folds +/-180 onto 180, so the reference works either way round.
        return Math.abs(TAG_FACE_ON_YAW_DEG - Math.abs(yaw));
    }

    // ---------------------------------------------------------------------
    // ID gate helpers
    // ---------------------------------------------------------------------

    /**
     * Every distinct tag ID in this frame that belongs to the active alliance,
     * sorted ascending, with the gate NOT applied.
     *
     * <p>This is what the bumper cycle walks. It deliberately ignores the
     * current gate: if the gate hid a tag, that tag must still be reachable by
     * pressing the bumper, otherwise a bad gate would be a dead end. The
     * alliance filter is still applied, so the gate never offers the other
     * team's tags.
     *
     * <p>A stale frame returns an empty list, so the cycle cannot offer IDs
     * that are no longer in view.
     */
    private static List<Integer> visibleIds(LLResult raw, int idMin, int idMax) {
        List<Integer> ids = new ArrayList<>();
        if (raw == null || !raw.isValid()
                || raw.getStaleness() > MAX_RESULT_AGE_MS) {
            return ids;
        }
        List<LLResultTypes.FiducialResult> tags = raw.getFiducialResults();
        if (tags == null) {
            return ids;
        }
        for (LLResultTypes.FiducialResult tag : tags) {
            int id = tag.getFiducialId();
            if (id < idMin || id > idMax) {
                continue;               // other alliance: not offered
            }
            if (!ids.contains(id)) {
                ids.add(id);
            }
        }
        Collections.sort(ids);
        return ids;
    }

    /**
     * Step the gate to the next entry in the cycle
     * {@code [-1, id0, id1, ...]}, where the ids are the ones currently in
     * view.
     *
     * <p>-1 ("any") is always the first stop, so pressing the bumper enough
     * times always returns to "no gate" without needing the tags to be there.
     * If the current gate is an ID that has since left the view, the walk
     * restarts from the "any" stop, so a press always lands on something real
     * instead of getting stuck.
     *
     * @param direction +1 for the next stop, -1 for the previous one
     */
    private void cycleGate(LLResult raw, int direction) {
        List<Integer> stops = new ArrayList<>();
        stops.add(-1);                          // "any" is always reachable
        stops.addAll(visibleIds(raw, teamMin(), teamMax()));  // then in-view IDs

        int index = stops.indexOf(idGate);
        if (index < 0) {
            // The gate is an ID that is not in view. Start from "any" so the
            // next press lands somewhere sensible.
            index = 0;
        }

        int count = stops.size();
        int next = ((index + direction) % count + count) % count;

        idGate = stops.get(next);
        heldTargets = null;                     // old pick may be gated out
        clearStickyPick();                      // the candidate set changed
        System.out.println("[Target] id gate -> "
                + (idGate < 0 ? "any" : "#" + idGate)
                + "  (visible " + idList(raw, teamMin(), teamMax()) + ")");
    }

    /** "any", "#3", "#3 #5" -- for telemetry and the log. */
    private static String idList(LLResult raw, int idMin, int idMax) {
        List<Integer> ids = visibleIds(raw, idMin, idMax);
        if (ids.isEmpty()) {
            return "none";
        }
        StringBuilder sb = new StringBuilder();
        for (int id : ids) {
            if (sb.length() > 0) {
                sb.append(' ');
            }
            sb.append('#').append(id);
        }
        return sb.toString();
    }

    // =====================================================================
    // TARGET ORDERING -- the three interchangeable strategies
    // =====================================================================
    //
    // Exactly one of the three blocks below is uncommented. Each block
    // contains BOTH the ORDER_NAME string and the orderTargets() method, so
    // deleting a block removes everything that belonged to that strategy.
    //
    // orderTargets() sorts the list IN PLACE. The caller then takes get(0).
    // An empty or single-entry list is fine for all three.
    //
    // Note on stability: none of these strategies remembers what it picked
    // last frame. If two tags are nearly identical in size, BY SIZE can
    // alternate between them from frame to frame. That is deliberate here --
    // this is the "basic" version. To make it sticky, keep the last chosen
    // id and only switch when a different tag beats it by some margin.
    // =====================================================================

    // ---------------------------------------------------------------------
    // STRATEGY A -- BY TAG FACING
    // ---------------------------------------------------------------------
    // Front-on tag first, measured from the tag's own orientation (facingDeg,
    // from the Limelight pose). The field tags point outward, so a tag showing
    // its face reads ~0 deg and one turned away reads ~180 deg; see
    // TAG_FACE_ON_YAW_DEG.
    //
    // This is the pick that matters when two same-team tags are in view: the
    // robot should aim at the one it can actually shoot at, not simply the
    // nearest, which may be edge-on or facing the other way.
    //
    // facingDeg is bucketed so two tags that are almost equally front-on do
    // not flip the pick; near-equal facing falls through to the nearest tag,
    // then to the one closest to the crosshair. A tag with no pose solve sorts
    // last because it cannot be judged.
    private static final String ORDER_NAME = "A - by tag facing (front-on first)";
    private static final double FACING_BUCKET_DEG = 10.0;
    private static final double DISTANCE_BUCKET_M = 0.10;

    private static void orderTargets(List<LLTarget> targets) {
        Collections.sort(targets, new Comparator<LLTarget>() {
            @Override
            public int compare(LLTarget a, LLTarget b) {
                int byFacing = Integer.compare(facingBucket(a), facingBucket(b));
                if (byFacing != 0) {
                    return byFacing;                    // most front-on first
                }
                int byRange = Integer.compare(rangeBucket(a), rangeBucket(b));
                if (byRange != 0) {
                    return byRange;                     // then nearest
                }
                return Double.compare(Math.abs(a.txnc), Math.abs(b.txnc));
            }
        });
    }

    /** Facing quantised to FACING_BUCKET_DEG, or MAX_VALUE when unknown. */
    private static int facingBucket(LLTarget t) {
        if (Double.isNaN(t.facingDeg)) {
            return Integer.MAX_VALUE;
        }
        return (int) Math.round(t.facingDeg / FACING_BUCKET_DEG);
    }

    /** Range quantised to DISTANCE_BUCKET_M, or MAX_VALUE when unknown. */
    private static int rangeBucket(LLTarget t) {
        if (!Double.isFinite(t.rangeM) || t.rangeM <= 0.0) {
            return Integer.MAX_VALUE;
        }
        return (int) Math.round(t.rangeM / DISTANCE_BUCKET_M);
    }
    // ---------------------------------------------------------------------
    // END STRATEGY A
    // ---------------------------------------------------------------------

    // ---------------------------------------------------------------------
    // STRATEGY B -- BY POSITION
    // ---------------------------------------------------------------------
    // Smallest |txnc| first, i.e. the tag nearest the middle of the camera.
    // That is the tag needing the least rotation, so it is the cheapest to
    // aim at. Ties are broken by area so the order is deterministic.
    //
    // To order left-to-right across the view instead, change the compare()
    // body below to:  return Double.compare(a.txnc, b.txnc);
    //
    // Everything below the dashed line is commented-out code. Select it and
    // uncomment it to use this strategy.
    // ---------------------------------------------------------------------
    // private static final String ORDER_NAME = "B - by position (most centred)";
    //
    // private static void orderTargets(List<LLTarget> targets) {
    //     Collections.sort(targets, new Comparator<LLTarget>() {
    //         @Override
    //         public int compare(LLTarget a, LLTarget b) {
    //             int byAngle = Double.compare(Math.abs(a.txnc), Math.abs(b.txnc));
    //             if (byAngle != 0) {
    //                 return byAngle;
    //             }
    //             return Double.compare(b.area, a.area);
    //         }
    //     });
    // }
    // ---------------------------------------------------------------------
    // END STRATEGY B
    // ---------------------------------------------------------------------

    // ---------------------------------------------------------------------
    // STRATEGY C -- RANDOM
    // ---------------------------------------------------------------------
    // Shuffles the list every frame. This is a TEST strategy, not a control
    // strategy: the pick will jump between tags while several are visible.
    // It is here to prove the pipeline really sees every tag and that the
    // rest of the targeting code does not secretly depend on the order.
    //
    // If you want a random pick that HOLDS, remember the chosen id and keep
    // returning it until it disappears, instead of shuffling each frame.
    //
    // Everything below the dashed line is commented-out code. Select it and
    // uncomment it to use this strategy. This one is not static, because it uses the `random` field
    //
    // ---------------------------------------------------------------------
    // private static final String ORDER_NAME = "C - random (reshuffled every frame)";
    //
    // private void orderTargets(List<LLTarget> targets) {
    //     Collections.shuffle(targets, random);
    // }
    // ---------------------------------------------------------------------
    // END STRATEGY C

    // =====================================================================
    // STICKY PICK -- shared by all three strategies
    // =====================================================================

    /**
     * Keeps the robot on the tag ID it already locked onto.
     *
     * <p>The ordering strategy runs first and produces a fresh pick every
     * frame. Two tags with near-equal scores, or a one-frame dropout in the 3D
     * pose, can then swap places and twitch the aim. This method fixes that:
     * if the ID the robot is already locked onto is still present in the LIVE
     * frame, it is moved back to the front and the lock is renewed.
     *
     * <p>The lock is only renewed by a live frame. A tag that has dropped out
     * of view gets {@link #STICKY_HOLD_MS} of grace, then the lock is released
     * and the strategy's pick is adopted. Nothing here ever aims at a tag that
     * is not in the current frame.
     *
     * @param targets ordered candidate list, modified in place
     * @param live    true when the current frame itself contained a target
     * @param now     current time, ms
     */
    private void applyStickyPick(List<LLTarget> targets, boolean live, long now) {
        if (!live || targets.isEmpty()) {
            // Nothing in this frame: keep the ID for a moment, but do not
            // renew it. If it stays gone past the grace period, release it.
            if (stickyId >= 0 && now - stickySeenMs > STICKY_HOLD_MS) {
                stickyId = -1;
            }
            return;
        }

        if (stickyId >= 0) {
            for (int i = 0; i < targets.size(); i++) {
                if (targets.get(i).id == stickyId) {
                    if (i > 0) {
                        targets.add(0, targets.remove(i));
                    }
                    stickySeenMs = now;          // live frame renews the lock
                    return;
                }
            }
            // Locked ID is not in this frame. Give it the grace period before
            // adopting a new pick, so a single dropped frame does not swap.
            if (now - stickySeenMs <= STICKY_HOLD_MS) {
                return;
            }
        }

        // Nothing locked, or the lock expired: adopt the strategy's pick.
        stickyId = targets.get(0).id;
        stickySeenMs = now;
    }

    /**
     * Drops the sticky lock. Called when the candidate set changes underneath
     * it -- alliance switch, ID gate step, pipeline change, or the debug
     * "drop target" button -- so an old ID cannot survive a filter change.
     */
    private void clearStickyPick() {
        stickyId = -1;
        stickySeenMs = 0L;
    }

    // =====================================================================
    // AIM
    // =====================================================================

    /**
     * Range-based aim speed multiplier: a straight (linear) DECREASE with
     * distance. Faster aiming when the tag is close.
     *
     * <p>1 + {@link #AIM_RANGE_BOOST} at {@link #AIM_RANGE_NEAR_M} or closer,
     * falling on a straight line to 1.0 at {@link #AIM_RANGE_FAR_M}, then
     * holding 1.0 for anything further. A negative range (no pose solve) means
     * "unknown", so it gets the plain 1.0.
     *
     * @param rangeM tag range in metres from the Limelight pose solve
     * @return the multiplier to apply to the aim command
     */
    private static double rangeSpeedScale(double rangeM) {
        if (!Double.isFinite(rangeM) || rangeM <= 0.0) {
            return 1.0;                                  // unknown range
        }
        if (rangeM <= AIM_RANGE_NEAR_M) {
            return 1.0 + AIM_RANGE_BOOST;                // full boost, held
        }
        if (rangeM >= AIM_RANGE_FAR_M) {
            return 1.0;                                  // normal speed, held
        }
        double t = (AIM_RANGE_FAR_M - rangeM)
                / (AIM_RANGE_FAR_M - AIM_RANGE_NEAR_M);
        return 1.0 + AIM_RANGE_BOOST * t;                // straight line
    }

    /**
     * Distance-based shooter velocity multiplier: a straight (linear) INCREASE
     * with tag range. Farther tags receive more shooter velocity.
     *
     * <p>1.0 at {@link #SHOOTER_RANGE_NEAR_M} or closer, rising to
     * 1 + {@link #SHOOTER_RANGE_BOOST} at {@link #SHOOTER_RANGE_FAR_M} or
     * farther. Invalid/no-pose ranges use the base shooter velocity (1.0x).
     * This shapes the requested velocity; it does not clamp motor output.
     */
    private static double shooterRangeScale(double rangeM) {
        if (!Double.isFinite(rangeM) || rangeM <= 0.0) {
            return 1.0;                                  // unknown range
        }
        if (rangeM <= SHOOTER_RANGE_NEAR_M) {
            return 1.0;                                  // base speed, held
        }
        if (rangeM >= SHOOTER_RANGE_FAR_M) {
            return 1.0 + SHOOTER_RANGE_BOOST;            // full range boost
        }
        double t = (rangeM - SHOOTER_RANGE_NEAR_M)
                / (SHOOTER_RANGE_FAR_M - SHOOTER_RANGE_NEAR_M);
        return 1.0 + SHOOTER_RANGE_BOOST * t;            // straight line
    }

    /** Flywheel velocity in encoder ticks/s for a tag range in metres. */
    private static double shooterTargetVelocityForRange(double rangeM) {
        double velocity = SHOOTER_TARGET_TICKS * shooterRangeScale(rangeM);
        return Double.isFinite(velocity) ? velocity : SHOOTER_TARGET_TICKS;
    }

    /**
     * The turn command that would centre this target, in -1..1.
     *
     * <p>Positive means "rotate clockwise / to the right", matching a target
     * that sits to the right of the camera centre. Nothing is applied to a
     * motor here; the value is returned so it can be printed or handed to a
     * drivetrain.
     *
     * <p>The maths is the overshoot predictor from "Limelight: Test":
     * a smoothed error rate extrapolates where the target will be after the
     * camera latency, and inside the fine zone the output becomes short
     * pulses so a small deadband does not cost a sweep past the target.
     */
    private double aimTurn(LLTarget target, long now) {
        // Aim at the tag centre plus the camera mount yaw correction. That
        // correction is constant, so it cancels out of the error-rate maths and
        // only shifts where the robot settles, never how hard it drives there.
        double error = target.txnc + cameraYawDeg();

        // A degenerate target (no crosshair solve yet, or a NaN from the
        // pipeline) must not reach the mixer: NaN would sail through the
        // clamps and land in setPower(). Treat it as "no error, no turn".
        if (Double.isNaN(error) || Double.isInfinite(error)) {
            aimError = 0.0;
            aimPredicted = 0.0;
            aimRateValid = false;
            pulseUntilMs = 0;
            return 0.0;
        }
        aimError = target.txnc;      // raw camera error, for the screen

        // --- measure how fast the error is moving -----------------------
        double dtCall = (now - lastAimCallMs) / 1000.0;
        lastAimCallMs = now;

        if (!aimRateValid) {
            // First frame of a new aim: start from rest.
            aimRateDps = 0.0;
            lastAimError = error;
            lastAimMs = now;
            aimRateValid = true;
        } else {
            double delta = error - lastAimError;
            if (Math.abs(delta) > 0.02) {
                double dt = (now - lastAimMs) / 1000.0;
                if (dt > 0.002) {
                    double raw = delta / dt;
                    aimRateDps = AIM_RATE_ALPHA * raw
                            + (1.0 - AIM_RATE_ALPHA) * aimRateDps;
                    aimRateDps = clamp(aimRateDps, -AIM_MAX_RATE_DPS, AIM_MAX_RATE_DPS);
                }
                lastAimError = error;
                lastAimMs = now;
            } else if (dtCall > 0.0) {
                // Nothing moved this poll; let a stale lead decay so it
                // cannot keep the robot turning. The decay uses real elapsed
                // time, so it behaves the same at any loop rate.
                aimRateDps *= Math.exp(-dtCall / AIM_RATE_DECAY_S);
            }
        }

        // --- extrapolate ------------------------------------------------
        double lookahead = AIM_LOOKAHEAD_S + target.stalenessMs / 1000.0;
        double predicted = error + aimRateDps * lookahead;

        // Never let the lead command a turn back the other way while the
        // target is still off-centre: brake instead.
        if ((error > 0.0 && predicted < 0.0)
                || (error < 0.0 && predicted > 0.0)) {
            predicted = 0.0;
        }
        aimPredicted = predicted;

        // --- decide -----------------------------------------------------
        if (Math.abs(predicted) <= TX_DEADBAND_DEG) {
            pulseUntilMs = 0;
            return 0.0;                                  // on target
        }

        if (Math.abs(predicted) <= FINE_ZONE_DEG) {
            // Fine zone: step in short pulses. Start a new pulse once the
            // previous pulse and its cooldown are done, so each pulse gets a
            // fresh camera frame to be judged by.
            if (now >= pulseUntilMs + FINE_COOLDOWN_MS) {
                double pulseMs = Math.min(
                        Math.abs(predicted) * FINE_MS_PER_DEG, FINE_PULSE_MAX_MS);
                pulseUntilMs = now + (long) pulseMs;
                pulseSign = Math.signum(predicted);
            }
            return (now < pulseUntilMs) ? pulseSign * FINE_PULSE_POWER : 0.0;
        }

        // Coarse zone: continuous turn with the predictor. Parked for a
        // moment (no translation) and the cap is allowed to be bigger.
        pulseUntilMs = 0;
        double turn = predicted * AIM_KP;
        if (Math.abs(turn) < AIM_MIN_POWER) {
            turn = Math.copySign(AIM_MIN_POWER, turn);
        }
        double coarseMax = idleBoost ? AIM_MAX_POWER_IDLE : AIM_MAX_POWER;
        double limit = Math.abs(predicted) < AIM_SLOW_ZONE_DEG
                ? AIM_SLOW_MAX_POWER
                : coarseMax;
        return clamp(turn, -limit, limit);
    }

    // ---------------------------------------------------------------------
    // Controls
    // ---------------------------------------------------------------------

    /**
     * Flips RED &lt;-&gt; BLUE. Shared by the INIT screen and the running match,
     * so the alliance can be chosen before START and still changed live.
     *
     * <p>Anything remembered about the old team is dropped: the held frame, the
     * sticky lock, and an ID gate that pointed into the other team's block.
     * Otherwise a red pick could survive into a blue match and the robot would
     * aim at a tag it is not allowed to shoot.
     */
    private void switchTeam() {
        teamRed = !teamRed;
        heldTargets = null;             // old pick belongs to the other team
        clearStickyPick();              // ...and so does the sticky lock
        if (idGate >= 0 && (idGate < teamMin() || idGate > teamMax())) {
            idGate = -1;                // gate pointed at the other team
        }
        System.out.println(String.format(
                "[Target] ALLIANCE -> %s  (tags %d-%d)",
                teamName(), teamMin(), teamMax()));
    }

    /**
     * The only control that works before START: choosing the alliance.
     *
     * <p>Called from the INIT loop. D-pad right flips RED/BLUE, exactly like it
     * does during the match, so the team shown on the Driver Station is the
     * team the OpMode will run with. Everything else is deliberately ignored
     * until START, so a stray button cannot start the shooter or arm the aim
     * while the robot is being carried onto the field.
     */
    private void handleInitSelection() {
        if (gamepad1.dpad_right && !prevDpadRight) {
            switchTeam();
        }
        prevDpadRight = gamepad1.dpad_right;
    }

    /**
     * Remembers the first exception seen in the running loop and prints it.
     *
     * <p>Non-fatal on purpose: the loop is structured so a camera, aim,
     * shooter or telemetry fault cannot stop the drivetrain. The Driver
     * Station shows the reason and the count on the "Fault" line, so a silent
     * robot always has an explanation. The text is deliberately sticky: a
     * one-off fault still gets seen at 25 Hz instead of vanishing before the
     * next screen refresh.
     */
    private void recordFault(RuntimeException e) {
        faultCount++;
        if (faultText.isEmpty()) {
            faultText = describe(e);
        }
        System.out.println(String.format("[Target] fault #%d: %s",
                faultCount, describe(e)));
    }

    /**
     * Re-runs the drive lookup while it has failed, at most once a second.
     *
     * <p>The hardware map is fully populated by the time the loop runs, so a
     * failure at INIT is normally a transient (hub still booting) or a real
     * name mismatch. Retrying costs nothing and turns the first case into a
     * working drivetrain instead of a dead robot.
     */
    private void retryDrive() {
        long now = System.currentTimeMillis();
        if (now - lastDriveRetryMs < 1000) {
            return;
        }
        lastDriveRetryMs = now;
        initDrive();
        if (driveReady) {
            System.out.println("[Target] drive recovered on retry: "
                    + nameOf(leftFront) + " " + nameOf(leftRear) + " "
                    + nameOf(rightFront) + " " + nameOf(rightRear));
        }
    }

    /**
     * Drive-critical controls. Called first every loop, OUTSIDE the camera
     * try/catch, because the drivetrain depends on all three and a camera
     * fault must not take them down.
     *
     * <p>RB is a HOLD: keep it down to stay armed, let go to disarm. The grid
     * frame re-anchors on every press. A rising edge arms; a falling edge
     * disarms. D-pad left flips the drivetrain sign live; D-pad right switches
     * alliance.
     */
    private void handleDriveControls() {
        // Right bumper is a HOLD: keep it down to stay armed, let go to
        // disarm. The grid frame re-anchors on every press.
        boolean armHeld = gamepad1.right_bumper;
        if (armHeld && !prevArmTrigger) {
            turnEnabled = true;
            // Arming anchors the grid to the heading the robot held just
            // before the press (tracked every loop while disarmed), so
            // "forward" is the direction it was last facing. It stays put
            // until the next press.
            if (!imuReady) {
                initImu();          // one retry, in case it was still booting
            }
            // Anchor to the heading the robot held just before the press. A
            // read that failed is not a real heading: fall back to a live
            // read, then to the last good one, then to 0; never poison the
            // grid with NaN.
            double imuNow = imuYawDeg();
            double anchor = Double.NaN;
            if (lastHeadingValid && Double.isFinite(lastDisarmedHeadingDeg)) {
                anchor = lastDisarmedHeadingDeg;
            }
            if (!Double.isFinite(anchor) && lastImuReadOk && Double.isFinite(imuNow)) {
                anchor = imuNow;
            }
            if (!Double.isFinite(anchor)) {
                anchor = 0.0;
            }
            gridYawZeroDeg = anchor;
            gridReady = imuReady;
            lastMoveMs = System.currentTimeMillis();
            idleBoost = false;
            aimRateValid = false;   // start the aim from rest
            pulseUntilMs = 0;
            System.out.println(String.format(
                    "[Target] ARMED (held)  grid zero %.1f  frame %s",
                    gridYawZeroDeg, driveFrameLabel()));
        } else if (!armHeld && prevArmTrigger) {
            turnEnabled = false;
            gridReady = false;
            aimRateValid = false;   // do not carry a lead into the next press
            pulseUntilMs = 0;
            stopDrive();
            System.out.println("[Target] disarmed (RB released)");
        }
        prevArmTrigger = armHeld;

        // D-pad left flips the drivetrain sign live. If the robot turns away
        // from the tag, press this once; no recompile needed.
        if (gamepad1.dpad_left && !prevDpadLeft) {
            yawSign = -yawSign;
            stopDrive();
            System.out.println("[Target] yaw sign -> " + (int) Math.signum(yawSign));
        }
        prevDpadLeft = gamepad1.dpad_left;

        // D-pad right switches alliance. The two tag blocks are disjoint, so
        // this is the only thing that decides whose tags are candidates.
        if (gamepad1.dpad_right && !prevDpadRight) {
            switchTeam();
        }
        prevDpadRight = gamepad1.dpad_right;
    }

    private void handleRampControls() {
        if (gamepad1.dpad_down && !prevDpadDown) {
            flowerRamp.down();
        }
        if (gamepad1.dpad_up && !prevDpadUp) {
            flowerRamp.up();
        }
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
    }

    private void handleButtons(LLResult raw) {
        // Swing the mechanism first: it is independent of the camera, so it
        // must work even when the Limelight is down.
        // --- shooter mechanism: identical to the match OpMode pidShooter ---
        // X / A are the flywheel, Y / B the floor intake, LB the feed wheel.
        // All edges. RB is the aim button (see handleDriveControls).
        if (gamepad1.x && !prevX) {
            shooterOn = true;
            System.out.println("[Target] flywheel ON");
        } else if (gamepad1.a && !prevA) {
            shooterOn = false;
            // Zero immediately on the button edge, not one loop later. The
            // per-loop updateShooter() also writes zero while off.
            stopFlywheel();
            System.out.println("[Target] flywheel OFF");
        }
        prevX = gamepad1.x;
        prevA = gamepad1.a;

        if (gamepad1.y && !prevY) {
            intakeOn = true;
            System.out.println("[Target] intake ON");
        } else if (gamepad1.b && !prevB) {
            intakeOn = false;
            // Floor intake off only; the feed wheel is a separate switch.
            stopMotor(intakeMotor, "intake");
            stopServo(intakeServoL, "intakeServoL");
            stopServo(intakeServoR, "intakeServoR");
            System.out.println("[Target] intake OFF");
        }
        prevY = gamepad1.y;
        prevB = gamepad1.b;

        if (gamepad1.left_bumper && !prevLeftBumper) {
            feedOn = !feedOn;
            if (!feedOn) {
                stopMotor(feedMotor, "shooterIntake/feed");
            }
            System.out.println("[Target] feed " + (feedOn ? "ON" : "OFF"));
        }
        prevLeftBumper = gamepad1.left_bumper;

        if (!limelightReady) {
            return;
        }

        if (gamepad2.dpad_up && !prevPad2DpadUp) {
            changePipeline(1);
        }
        if (gamepad2.dpad_down && !prevPad2DpadDown) {
            changePipeline(-1);
        }

        // Back / Start step the ID gate: LB is the feed wheel and RB now aims.
        // The raw frame is passed in so the cycle can offer the IDs that are
        // actually in view.
        if (gamepad1.start && !prevStart) {
            cycleGate(raw, 1);
        }
        if (gamepad1.back && !prevBack) {
            cycleGate(raw, -1);
        }

        // Camera recovery and debug helpers moved to the optional second
        // controller, so they cannot be hit by mistake during a match.
        if (gamepad2.x && !prevPad2X) {
            limelight.reloadPipeline();
            System.out.println("[Target] reload pipeline " + pipeline);
        }
        if (gamepad2.y && !prevPad2Y) {
            limelight.stop();
            limelight.start();
            System.out.println("[Target] stream restarted");
        }
        if (gamepad2.b && !prevPad2B) {
            heldTargets = null;
            clearStickyPick();
            System.out.println("[Target] held target dropped");
        }

        // gamepad2 D-pad nudges the camera mount yaw, 0.5 deg a press.
        if (gamepad2.dpad_right && !prevPad2DpadRight) {
            adjustAimTrim(AIM_TRIM_STEP_DEG);
        }
        if (gamepad2.dpad_left && !prevPad2DpadLeft) {
            adjustAimTrim(-AIM_TRIM_STEP_DEG);
        }

        prevPad2DpadUp  = gamepad2.dpad_up;
        prevPad2DpadDown = gamepad2.dpad_down;
        prevBack        = gamepad1.back;
        prevStart       = gamepad1.start;
        prevPad2X       = gamepad2.x;
        prevPad2Y       = gamepad2.y;
        prevPad2B       = gamepad2.b;
        prevPad2DpadLeft  = gamepad2.dpad_left;
        prevPad2DpadRight = gamepad2.dpad_right;
    }

    private void changePipeline(int delta) {
        pipeline = (pipeline + delta + PIPELINE_COUNT) % PIPELINE_COUNT;
        limelight.pipelineSwitch(pipeline);
        heldTargets = null;
        clearStickyPick();              // a different pipeline may see other IDs
        System.out.println("[Target] pipeline " + pipeline);
    }

    // ---------------------------------------------------------------------
    // Telemetry + log
    // ---------------------------------------------------------------------

    private void show(LLResult raw, List<LLTarget> ordered, LLTarget chosen,
                      double turn, double applied) {
        // ALLIANCE BANNER -- deliberately the very first line, and loud. This is
        // the one setting that has to be right before the match, so it must be
        // impossible to miss on the Driver Station. The inactive team is still
        // listed, greyed by plain text, so it is obvious what the alternative
        // is and which one is live.
        boolean atInit = !isStarted();
        String red  = teamRed  ? ">>> RED <<<"  : "    RED    ";
        String blue = !teamRed ? ">>> BLUE <<<" : "    BLUE    ";
        telemetry.addData("=== ALLIANCE ===", String.format(
                "%s   %s", red, blue));
        telemetry.addData("Tags", String.format(
                "RED %d-%d   |   BLUE %d-%d",
                TEAM_RED_MIN, TEAM_RED_MAX, TEAM_BLUE_MIN, TEAM_BLUE_MAX));
        if (atInit) {
            telemetry.addData(">>> CHANGE TEAM <<<",
                    "D-pad RIGHT, then press START");
        }

        // If the drivetrain was not built, say so in the loudest way the
        // screen allows, with the reason. "Cannot move" must never happen
        // silently.
        if (!driveReady) {
            telemetry.addData(">>> CANNOT MOVE <<<", driveError.isEmpty()
                    ? "no drive" : driveError);
        } else if (driveBoundByElimination) {
            telemetry.addData(">>> CHECK MOTORS <<<",
                    "no known motor names; bound by elimination, order guessed");
        }

        telemetry.addData("Limelight", limelightReady
                ? "OK  " + limelightSource
                : "NOT READY " + limelightError);

        // The drive line is deliberately near the top: it is the state that
        // decides whether the robot can move.
        telemetry.addData("Turn", driveReady
                ? String.format("%s (RB hold)  sign %+d  cmd %+.3f%s",
                turnEnabled ? "ARMED" : "off",
                (int) Math.signum(yawSign),
                applied,
                idleBoost ? "  BOOST" : "")
                : "no drive: " + driveError);
        if (!driveReady) {
            // The names the hub really has, so a typo in the config shows up
            // next to the names this file wanted.
            telemetry.addData("Config motors", configuredMotorNames());
        }

        // Stick line: which frame the sticks are read in, the direction after
        // snapping (raw -> snapped when the snap actually moved it), the
        // magnitude, and the TRANSLATION that actually reached the mixer after
        // the grid frame was applied. A nonzero "-> fwd/str" with a robot that
        // does not move is a hardware problem, not a code one.
        telemetry.addData("Drive", driveReady
                ? String.format("%s  stick %s  mag %.2f  -> fwd %+.2f str %+.2f",
                driveFrameLabel(),
                stickSnapped
                        ? String.format("%.0f->%.0f", stickRawAngleDeg, stickAngleDeg)
                        : String.format("%.0f", stickAngleDeg),
                stickMag, driveAxialCmd, driveLateralCmd)
                : "-");

        // The very end of the chain: the four powers handed to the motors.
        // Nonzero here + still wheels = wiring, hub or brake, never this code.
        telemetry.addData("Wheels", driveReady
                ? String.format("fl %+.2f  fr %+.2f  bl %+.2f  br %+.2f",
                wheelFl, wheelFr, wheelBl, wheelBr)
                : "not driving");

        // Anything the running loop caught. Sticky, so a one-off fault is still
        // readable. A count that keeps climbing is a real, repeating problem.
        if (!faultText.isEmpty()) {
            telemetry.addData("Fault", String.format("%dx  %s", faultCount, faultText));
        }

        // Discovery only: the configured motors that are not part of the
        // drivetrain (shooter, intake, ...). Nothing here is powered.
        telemetry.addData("Aux motors", auxMotorSummary);

        telemetry.addData("Intake", intakeMotor == null
                ? "missing"
                : String.format("%s (Y/B)  %.2f",
                intakeOn ? "ON" : "off",
                intakeOn ? INTAKE_POWER : 0.0));
        telemetry.addData("Shooter", shooterMotor == null
                ? "missing"
                : String.format("%s (X/A)  %.0f / %.0f t/s  %.0f rpm  feed %s",
                shooterOn ? "ON" : "off",
                shooterTicks,
                shooterTargetTicks,
                shooterRpm,
                feedOn ? String.format("%.2f (LB)", FEED_POWER) : "off (LB)"));
        telemetry.addData("Blocker", blocker == null
                ? "absent"
                : "parked closed (no control)");
        telemetry.addData("Flower ramp", flowerRamp.isDown()
                ? "down (D-pad down)"
                : "up (D-pad up)");
        telemetry.addData("Flower ramp angle", "L %.1f deg / R %.1f deg",
                flowerRamp.leftAngleDegrees(), flowerRamp.rightAngleDegrees());

        LLStatus status = cachedStatus();
        if (status != null) {
            telemetry.addData("Camera", String.format(
                    "pipe %d (%s)  fps %.0f  %.0f C  cpu %.0f%%",
                    status.getPipelineIndex(), nullToDash(status.getPipelineType()),
                    status.getFps(), status.getTemp(), status.getCpu()));
        } else {
            telemetry.addData("Camera", "no status yet");
        }

        if (raw == null) {
            telemetry.addData("Result", "no result (is the stream started?)");
        } else {
            telemetry.addData("Result", String.format(
                    "%s  pipe %d (%s)  %d ms old  cap %.1f ms  tags %d",
                    raw.isValid() ? "live" : "empty",
                    raw.getPipelineIndex(),
                    nullToDash(raw.getPipelineType()),
                    raw.getStaleness(),
                    raw.getCaptureLatency(),
                    countTags(raw)));
        }

        telemetry.addData("Order", ORDER_NAME);

        // Both teams' visible counts, so it is obvious which block the tags in
        // front of the robot belong to. The active team is the one in the
        // banner at the top.
        telemetry.addData("In view", String.format(
                "RED %d   |   BLUE %d",
                visibleIds(raw, TEAM_RED_MIN, TEAM_RED_MAX).size(),
                visibleIds(raw, TEAM_BLUE_MIN, TEAM_BLUE_MAX).size()));

        // The gate, and every ID that is actually in view. When those two
        // disagree, "Target: none" is the gate working, not a camera fault.
        telemetry.addData("Gate", String.format(
                "%s  (visible %s)  Back/Start to change",
                idGate < 0 ? "any" : "#" + idGate,
                idList(raw, teamMin(), teamMax())));

        if (chosen == null) {
            telemetry.addData("Target", "none");
            telemetry.addData("Aim", "-");
            telemetry.addData("List", idGate < 0
                    ? "no " + teamName() + " tags in view"
                    : "gate #" + idGate + " matched nothing in this frame");
            return;
        }

        String facingText = Double.isNaN(chosen.facingDeg)
                ? "-"
                : String.format("%.0f", chosen.facingDeg);
        telemetry.addData("Target", String.format(
                "%s%s  tx %+.1f  ty %+.1f  ta %.4f  range %s  face %s",
                targetLive ? "" : "HELD ",
                chosen.label, chosen.tx, chosen.ty, chosen.area,
                fmtRange(chosen.rangeM), facingText));

        telemetry.addData("Aim", targetLive
                ? String.format(
                "err %+.1f  rate %+.0f dps  pred %+.1f  turn %+.3f  boost %.2fx  cam %+.1f",
                aimError, aimRateDps, aimPredicted, turn,
                aimRangeScale, cameraYawDeg())
                : String.format(turnEnabled
                ? "no tag: right stick rotates  (cmd %+.3f)"
                : "no tag, turn %+.3f (not chasing)", applied));

        // The whole ordered list, so it is obvious what the strategy did.
        StringBuilder sb = new StringBuilder();
        int shown = 0;
        for (LLTarget t : ordered) {
            if (shown >= MAX_LISTED) {
                sb.append(" ...");
                break;
            }
            if (shown > 0) {
                sb.append("  ");
            }
            sb.append(String.format("#%d ta %.3f f %.0f", t.id, t.area, t.facingDeg));
            shown++;
        }
        telemetry.addData("List", sb.toString());
    }

    private void log(LLResult raw, List<LLTarget> ordered, LLTarget chosen,
                     double turn, double applied, long now) {
        if (now - lastLogMs < LOG_INTERVAL_MS || raw == null) {
            return;
        }
        lastLogMs = now;

        System.out.println(String.format(
                "[Target] %s | pipe=%d tags=%d team=%s gate=%s sticky=%s chosen=%s turn=%.3f sign=%+d %s%s",
                ORDER_NAME,
                raw.getPipelineIndex(),
                visibleIds(raw, teamMin(), teamMax()).size(),
                teamName(),
                idGate < 0 ? "any" : "#" + idGate,
                stickyId < 0 ? "none" : "#" + stickyId,
                chosen == null ? "none" : (targetLive ? chosen.label : chosen.label + " (held)"),
                turn,
                (int) Math.signum(yawSign),
                turnEnabled ? "armed" : "off",
                driveReady ? "" : " (no drive)"));

        System.out.println(String.format(
                "[Target]   drive %s stick=%.0f mag=%.2f%s cmd=%.3f",
                driveFrameLabel(),
                stickAngleDeg, stickMag,
                stickSnapped ? String.format(" (snap from %.0f)", stickRawAngleDeg) : "",
                driveYawCmd));

        for (LLTarget t : ordered) {
            System.out.println(String.format(
                    "[Target]   %s tx=%.1f ty=%.1f area=%.4f range=%.2f yaw=%.0f",
                    t.label, t.tx, t.ty, t.area, t.rangeM, t.tagYawDeg));
        }
    }

    private static int countTags(LLResult raw) {
        if (raw == null || !raw.isValid()) {
            return 0;
        }
        List<LLResultTypes.FiducialResult> tags = raw.getFiducialResults();
        return tags == null ? 0 : tags.size();
    }

    // ---------------------------------------------------------------------
    // Small helpers
    // ---------------------------------------------------------------------

    private static String nullToDash(String value) {
        return value == null || value.isEmpty() ? "-" : value;
    }

    private static String fmtRange(double metres) {
        return (metres > 0.0 && metres < 1000.0)
                ? String.format("%.2f m", metres)
                : "--";
    }

    private static double clamp(double value, double lo, double hi) {
        return value < lo ? lo : (value > hi ? hi : value);
    }

    // ---------------------------------------------------------------------
    // Data
    // ---------------------------------------------------------------------

    /**
     * One AprilTag, as seen in a single frame.
     *
     * <p>Deliberately a plain data holder: no behaviour, no history. Anything
     * that needs memory (the aim rate) lives in the OpMode, so this class
     * stays easy to copy into another file.
     *
     * <p>Named LLTarget rather than Target because OnBotJava's auto-import
     * likes to add "import java.lang.annotation.Target" when it sees that
     * bare name, which then breaks the file.
     */
    private static class LLTarget {
        int    id;             // fiducial id
        String label;          // e.g. "36h11 #3"
        double tx;             // angle to the crosshair, degrees
        double txnc;           // angle to the camera centre, degrees  <-- aim
        double ty;             // vertical angle to the crosshair
        double tync;           // vertical angle to the camera centre
        double area;           // raw ta from the Limelight, not normalised
        double rangeM;         // metres, negative when there is no pose solve
        double tagYawDeg;      // tag yaw in camera space, NaN without a pose
        double facingDeg;      // how far the tag faces us: 0 = front on, 180 = back
        double stalenessMs;    // age of the frame this came from
    }
}

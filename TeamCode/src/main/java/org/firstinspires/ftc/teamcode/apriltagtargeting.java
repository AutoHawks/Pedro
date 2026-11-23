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
 *   ARMED (press Y) is "aim + grid":
 *       left stick   translate in a FIXED field frame anchored to the heading
 *                    the robot held just before Y was pressed, so the chassis
 *                    heading stops mattering: push forward and it drives the
 *                    same compass direction however the robot is turned
 *       rotation     the AprilTag aim owns it; the right stick is ignored
 *
 *   The grid stays put until the next arm; pressing Y again re-anchors it to
 *   wherever the robot was last facing.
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
 * SHOOTER TEST  (boilerplate for tuning, not a match sequence)
 * ---------------------------------------------------------------------------
 *   LT toggles the floor intake on and off. It is completely independent of
 *   everything else and stays where you put it.
 *
 *   RT is HELD, not toggled, and runs a three-state machine:
 *
 *       IDLE      everything off
 *       SPIN_UP   flywheel at full power, feed still off
 *       FEEDING   flywheel still at full power, feed wheel now running
 *
 *   SPIN_UP lasts SHOOTER_SPINUP_MS (0.8 s) so the flywheel reaches speed
 *   before a ball is pushed in. Release RT at any point and it drops straight
 *   back to IDLE, which also stops the feed immediately.
 *
 *   Powers are all 1.0 for now. The "Shooter" line shows the state, the two
 *   powers, and RPM from the shooter's encoder, so the 0.8 s and the powers
 *   can be tuned against a real number. If a motor spins the wrong way, flip
 *   its setDirection() line in initShooter().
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
 *     A  BY SIZE       biggest apparent area first   (nearest / clearest)
 *     B  BY POSITION   smallest |tx| first           (most centred in view)
 *     C  RANDOM        shuffled every frame          (test / sanity check)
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
 *   TEAM_RED_START is only the boot value; D-pad right flips the alliance live
 *   and clears any held target, so one robot can be switched between red and
 *   blue without recompiling. Switching also resets the ID gate to "any" if it
 *   was pointing at the other team's block.
 *
 *   The bumper gate cycle is alliance-aware: it only offers "any" plus the
 *   active team's IDs that are actually in view.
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
 *   At runtime the bumpers walk the gate through "any" plus the IDs actually
 *   in view, so you can point at any tag without recompiling:
 *
 *       RB   next ID       (-1 -> #2 -> #5 -> -1 ...)
 *       LB   previous ID
 *
 *   TARGET_ID_GATE is only the STARTUP value. If the gate is set to an ID that
 *   is not in view, the target reads "none" on purpose -- that is the gate
 *   doing its job, not a detection failure.
 *
 * ---------------------------------------------------------------------------
 * WHAT IT PRINTS
 * ---------------------------------------------------------------------------
 *   Limelight   connection state and how the device was found
 *   Camera      pipeline index/type, fps, temperature, CPU
 *   Result      live or held, frame age, capture latency, tag count
 *   Order       which strategy is compiled in
 *   Team        active alliance, its ID block, and how many are in view
 *   Gate        the active ID gate and every ID currently visible
 *   Turn        armed/disarmed, live sign, the turn command in use, BOOST
 *   Drive       stick frame (robot / grid + heading), snapped stick angle,
 *               and stick magnitude
 *   Aux motors  every configured DcMotor that is not one of the four drive
 *               motors (shooter, intake, ...). Discovery only: not powered.
 *   Intake      on/off (LT toggle)
 *   Shooter     state machine, flywheel power, feed power, shooter RPM
 *   Config motors  every DcMotor name the hub actually has (only shown when
 *               the four drive motors could not be found, so a config typo is
 *               visible on the Driver Station instead of guessed at)
 *   Target      the chosen tag: family, id, tx/ty, raw area, range
 *   Aim         error, error rate, predicted error, turn command
 *   List        the whole ordered list, first few entries
 *
 * ---------------------------------------------------------------------------
 * CONTROLS
 * ---------------------------------------------------------------------------
 *   Y .................. arm / disarm aim + grid (starts disarmed)
 *   left stick ......... drive (snaps to 8 spokes within 4 deg)
 *   right stick ........ rotate, disarmed only
 *   LT ................. toggle the floor intake on / off
 *   RT (hold) .......... shoot: flywheel spins up, then feeds after 0.8 s;
 *                        both stay on while held
 *   D-pad left ......... flip the drivetrain turn direction, live
 *   D-pad right ........ switch alliance RED <-> BLUE, live
 *   D-pad up / down .... previous / next pipeline (0 - 9)
 *   LB / RB ............ previous / next AprilTag ID gate ("any", then each
 *                        ID of the active team currently in view)
 *   B .................. reload the active pipeline
 *   X .................. drop the held target
 *   A .................. restart the Limelight stream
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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.SerialNumber;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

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
    private static final String[] LEFT_FRONT_NAMES  = { "leftFront",  "frontLeft",  "fl" };
    private static final String[] LEFT_REAR_NAMES   = { "leftRear",   "backLeft",   "bl" };
    private static final String[] RIGHT_FRONT_NAMES = { "rightFront", "frontRight", "fr" };
    private static final String[] RIGHT_REAR_NAMES  = { "rightRear",  "backRight",  "br" };

    // ---------------------------------------------------------------------
    // Shooter motor names. Same candidate-list idea. "intake" is the floor
    // intake, "shooter" is the flywheel, "shooterIntake" is the feed wheel
    // that pushes a ball into the flywheel.
    // ---------------------------------------------------------------------
    private static final String[] INTAKE_NAMES  = { "intake", "Intake" };
    private static final String[] SHOOTER_NAMES = { "shooter", "Shooter", "flywheel" };
    private static final String[] FEED_NAMES    = { "shooterIntake", "shooter_intake",
            "feed", "Feed" };

    // ---------------------------------------------------------------------
    // Shooter test -- boilerplate for tuning, not a match-ready sequence
    // ---------------------------------------------------------------------
    // LT toggles the intake. RT is HELD to shoot: the flywheel spins up first,
    // then after SHOOTER_SPINUP_MS the feed wheel starts so the ball goes in
    // while the shooter is already at speed. Release RT and everything stops.
    private static final double INTAKE_POWER           = 1.0;
    private static final double SHOOTER_POWER          = 1.0;
    private static final double FEED_POWER             = 1.0;
    private static final long   SHOOTER_SPINUP_MS      = 800;
    private static final double TRIGGER_THRESHOLD      = 0.5;

    // RPM readout. goBILDA 5202 motors have 28 encoder counts per revolution
    // of the MOTOR shaft; set SHOOTER_GEAR_RATIO to the gearbox ratio to get
    // output-shaft RPM instead (e.g. 19.2 for a 19.2:1). Only affects the
    // number on screen, never the motor power.
    private static final double SHOOTER_COUNTS_PER_REV = 28.0;
    private static final double SHOOTER_GEAR_RATIO     = 1.0;
    private static final long   RPM_SAMPLE_MS          = 100;
    private static final double RPM_ALPHA              = 0.4;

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
    // the last non-empty list is reused for this long.
    private static final long   HOLD_LAST_MS      = 500;
    // A result older than this counts as "no target" no matter what it says.
    private static final double MAX_RESULT_AGE_MS = 500.0;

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
    // This is only the STARTUP value. The bumpers change it at runtime, so you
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
    // TEAM_RED_START is only the value the OpMode boots with; D-pad right flips
    // it live, so a shared robot can be switched between alliances without a
    // recompile.
    private static final int     TEAM_RED_MIN     = 31;
    private static final int     TEAM_RED_MAX     = 37;
    private static final int     TEAM_BLUE_MIN    = 38;
    private static final int     TEAM_BLUE_MAX    = 45;
    private static final boolean TEAM_RED_START   = true;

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

    // The live ID gate. Starts at the constant above and is changed by the
    // bumpers. -1 means "any tag".
    private int         idGate          = TARGET_ID_GATE;

    // The live alliance. D-pad right flips it; TEAM_RED_START is the boot value.
    private boolean     teamRed         = TEAM_RED_START;

    private LLStatus cachedStatus;
    private long     cachedStatusMs;
    private boolean  cachedStatusValid;
    private long     lastLogMs;

    // Last non-empty frame, reused briefly so the display does not flicker.
    private List<LLTarget> heldTargets;
    private long           heldMs;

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

    // Only used by STRATEGY C. Harmless when that block is deleted.
    private final Random random = new Random();

    // Drivetrain. driveReady stays false when the four motors are not all in
    // the robot configuration; the camera half then runs on its own.
    private DcMotor leftFront;
    private DcMotor leftRear;
    private DcMotor rightFront;
    private DcMotor rightRear;
    private boolean driveReady;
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
    private String  imuError = "";
    private double  gridYawZeroDeg;
    private boolean gridReady;

    // Heading the robot held while it was NOT aiming, refreshed every loop.
    // Arming anchors the grid to this, so the reference is the heading from
    // before Y was pressed rather than a sample taken after it.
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

    // Every configured DcMotor that is NOT one of the four drive motors,
    // resolved once at INIT. Pure discovery: nothing here is powered.
    private String  auxMotorSummary = "?";

    // Shooter test. Any of these can be null on a robot without the mechanism;
    // every write is null-checked.
    private DcMotor intakeMotor;
    private DcMotor shooterMotor;
    private DcMotor feedMotor;
    private boolean intakeOn;
    private boolean prevIntakeTrigger;
    private ShootState shootState = ShootState.IDLE;
    private long    spinUpMs;
    private double  shooterRpm;
    private long    lastRpmMs;
    private int     lastRpmPos;

    private boolean prevDpadUp, prevDpadDown, prevDpadLeft, prevDpadRight, prevA, prevB, prevX, prevY;
    // Bumper edge detection, used to step the ID gate.
    private boolean prevLeftBumper, prevRightBumper;

    // ---------------------------------------------------------------------
    // OpMode
    // ---------------------------------------------------------------------

    @Override
    public void runOpMode() {
        initLimelight();
        initDrive();
        initAuxMotors();
        initShooter();
        initImu();

        // Live values while sitting at INIT, so the pipeline can be checked
        // before START.
        while (!isStarted() && !isStopRequested()) {
            LLResult raw = poll();
            show(raw, null, null, 0.0, 0.0);
            telemetry.update();
            sleep(50);
        }

        long lastTelemetryMs = 0;
        try {
            while (opModeIsActive()) {
                long now = System.currentTimeMillis();
                LLResult raw = poll();
                // The gate is applied to the RAW frame, so the bumper cycle
                // below always sees every tag that is actually in view.
                handleButtons(raw);

                // The shooter test is independent of the camera, so it runs
                // even when the Limelight is down.
                updateShooter(now);

                List<LLTarget> targets = buildTargets(raw, idGate, teamMin(), teamMax());
                if (!targets.isEmpty()) {
                    heldTargets = targets;
                    heldMs = now;
                } else if (heldTargets != null && now - heldMs <= HOLD_LAST_MS) {
                    targets = heldTargets;
                } else {
                    heldTargets = null;
                }

                // The strategy decides the order; the first entry is the pick.
                orderTargets(targets);
                LLTarget chosen = targets.isEmpty() ? null : targets.get(0);

                // Sticks first: the aim's power cap depends on whether the
                // robot is parked, and that has to be known before aimTurn().
                readSticks(now);

                // The aim is always computed when there is a target, even
                // disarmed, so the Aim line keeps showing live numbers.
                double turn = 0.0;
                if (chosen != null) {
                    turn = aimTurn(chosen, now);
                } else {
                    // No target: forget the learned rate so the next acquire
                    // starts from rest instead of inheriting a stale lead.
                    aimRateValid = false;
                    pulseUntilMs = 0;
                }

                // Only now does anything reach a motor.
                driveStep(turn);

                // The screen is the slow part; the motors are not. Refresh it
                // at 25 Hz and let the control loop keep its own pace.
                if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
                    lastTelemetryMs = now;
                    show(raw, targets, chosen, turn, driveYawCmd);
                    log(raw, targets, chosen, turn, driveYawCmd, now);
                    telemetry.update();
                }

                // Yield so the Limelight poll thread and the IMU keep their
                // slice; without this the loop can spin and starve them.
                sleep(LOOP_SLEEP_MS);
            }
        } finally {
            stopDrive();
            stopShooter();
            stopLimelight();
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

        stopDrive();
        driveReady = true;
    }

    /** First name in the list that exists in the configuration, or null. */
    private DcMotor findMotor(String[] names) {
        for (String name : names) {
            try {
                DcMotor motor = hardwareMap.tryGet(DcMotor.class, name);
                if (motor != null) {
                    return motor;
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
    // Shooter test
    // ---------------------------------------------------------------------
    //
    // A deliberately small state machine, meant for tuning:
    //
    //   IDLE     everything off
    //   SPIN_UP  flywheel at SHOOTER_POWER, feed still off. This is the 0.8 s
    //            that lets the shooter reach speed before a ball arrives.
    //   FEEDING  flywheel still at power, feed wheel at FEED_POWER.
    //
    // RT is HELD: releasing it at any point drops straight back to IDLE. LT is
    // a toggle for the floor intake and is completely independent.

    /** Which part of the shoot sequence is running. */
    private enum ShootState {
        IDLE,
        SPIN_UP,
        FEEDING
    }

    /**
     * Finds the three shooter motors by candidate name and parks them.
     *
     * <p>A missing motor is not fatal: the line on screen says which ones were
     * found, and the state machine simply writes nothing to the missing ones.
     */
    private void initShooter() {
        intakeMotor  = findMotor(INTAKE_NAMES);
        shooterMotor = findMotor(SHOOTER_NAMES);
        feedMotor    = findMotor(FEED_NAMES);

        // Directions. If one of these runs the wrong way, flip its line.
        if (intakeMotor != null) {
            intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotor.setPower(0.0);
        }
        if (shooterMotor != null) {
            shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            // FLOAT, not BRAKE: a flywheel should coast down rather than be
            // stopped hard every time the button is released.
            shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooterMotor.setPower(0.0);
        }
        if (feedMotor != null) {
            feedMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            feedMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            feedMotor.setPower(0.0);
        }

        lastRpmMs = 0;
        shooterRpm = 0.0;
        shootState = ShootState.IDLE;
        System.out.println(String.format(
                "[Target] shooter: intake=%s shooter=%s feed=%s",
                nameOf(intakeMotor), nameOf(shooterMotor), nameOf(feedMotor)));
    }

    private static String nameOf(DcMotor motor) {
        return motor == null ? "missing" : motor.getDeviceName();
    }

    /**
     * One step of the shooter test. Called every control loop, not on a button
     * edge, so the SPIN_UP -> FEEDING transition happens on its own.
     */
    private void updateShooter(long now) {
        // --- intake: LT toggles ----------------------------------------
        boolean intakePressed = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        if (intakePressed && !prevIntakeTrigger) {
            intakeOn = !intakeOn;
            System.out.println("[Target] intake " + (intakeOn ? "ON" : "OFF"));
        }
        prevIntakeTrigger = intakePressed;
        setPower(intakeMotor, intakeOn ? INTAKE_POWER : 0.0);

        // --- shooter: RT held ------------------------------------------
        boolean held = gamepad1.right_trigger > TRIGGER_THRESHOLD;

        if (!held) {
            if (shootState != ShootState.IDLE) {
                shootState = ShootState.IDLE;
                System.out.println("[Target] shooter released");
            }
        } else if (shootState == ShootState.IDLE) {
            shootState = ShootState.SPIN_UP;
            spinUpMs = now;
            System.out.println("[Target] shooter spin-up");
        } else if (shootState == ShootState.SPIN_UP
                && now - spinUpMs >= SHOOTER_SPINUP_MS) {
            shootState = ShootState.FEEDING;
            System.out.println("[Target] shooter feeding");
        }

        setPower(shooterMotor, shootState == ShootState.IDLE ? 0.0 : SHOOTER_POWER);
        setPower(feedMotor, shootState == ShootState.FEEDING ? FEED_POWER : 0.0);

        updateShooterRpm(now);
    }

    /**
     * RPM from the shooter's encoder, smoothed. The encoder keeps counting in
     * RUN_WITHOUT_ENCODER, so nothing has to change mode. A robot whose
     * shooter encoder is not wired simply reads 0.
     */
    private void updateShooterRpm(long now) {
        if (shooterMotor == null) {
            shooterRpm = 0.0;
            return;
        }
        try {
            int pos = shooterMotor.getCurrentPosition();
            if (lastRpmMs == 0) {
                lastRpmMs = now;
                lastRpmPos = pos;
                return;
            }
            long dt = now - lastRpmMs;
            if (dt < RPM_SAMPLE_MS) {
                return;
            }
            double revs = (pos - lastRpmPos)
                    / (SHOOTER_COUNTS_PER_REV * SHOOTER_GEAR_RATIO);
            double rpm = revs * 60000.0 / dt;
            shooterRpm = RPM_ALPHA * rpm + (1.0 - RPM_ALPHA) * shooterRpm;
            lastRpmPos = pos;
            lastRpmMs = now;
        } catch (RuntimeException e) {
            shooterRpm = 0.0;
        }
    }

    private void stopShooter() {
        setPower(intakeMotor, 0.0);
        setPower(shooterMotor, 0.0);
        setPower(feedMotor, 0.0);
        intakeOn = false;
        shootState = ShootState.IDLE;
    }

    private static void setPower(DcMotor motor, double power) {
        if (motor != null) {
            motor.setPower(power);
        }
    }

    // ---------------------------------------------------------------------
    // Driving
    // ---------------------------------------------------------------------
    //
    // Two personalities, selected by Y:
    //
    //   DISARMED  ordinary mecanum driving. The left stick translates in the
    //             robot's own frame and the right stick rotates. This is the
    //             "normal driving" mode, and it is where the OpMode starts.
    //
    //   ARMED     aim + grid. The left stick still translates, but in a FIXED
    //             field frame captured the instant Y was pressed, so the
    //             robot's heading stops mattering to the sticks: push forward
    //             and it drives the same compass direction no matter which way
    //             the chassis is facing. The right stick is ignored; the
    //             AprilTag aim owns rotation instead.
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
        if (!turnEnabled && imuReady) {
            lastDisarmedHeadingDeg = imuYawDeg();
            lastHeadingValid = true;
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
     * comes from the sticks; rotation comes from the right stick when
     * disarmed and from the aim when armed.
     *
     * @param aimTurn the aim command, positive = clockwise (0 when no target)
     */
    private void driveStep(double aimTurn) {
        if (!driveReady) {
            driveYawCmd = 0.0;
            return;
        }

        double axial   = stickAxial;
        double lateral = stickLateral;

        // Armed: rotate the stick vector out of the fixed grid frame and into
        // the robot's current frame, so the sticks mean compass directions.
        // h is CCW-positive, so a robot turned left by h needs the command
        // turned right by h to stay on the same compass heading.
        if (turnEnabled && gridReady && imuReady) {
            double h = Math.toRadians(gridHeadingDeg());
            double c = Math.cos(h);
            double s = Math.sin(h);
            double a = axial * c - lateral * s;
            double l = axial * s + lateral * c;
            axial = a;
            lateral = l;
        }

        double yaw;
        if (turnEnabled) {
            // Aim owns rotation while armed. Translating derates it: the
            // harder the stick is pushed, the smaller the aim's share, so the
            // robot does not carve a curve while the driver is trying to go
            // straight. Once the stick has been centred for IDLE_BOOST_MS the
            // full parked cap is allowed instead.
            double cap;
            if (idleBoost) {
                cap = TURN_MAX_POWER_IDLE;
            } else {
                double push = clamp(stickMag, 0.0, 1.0);
                cap = TURN_MAX_POWER * (1.0 - MOVE_AIM_DERATE * push);
            }
            yaw = clamp(aimTurn, -cap, cap);
        } else {
            double raw = gamepad1.right_stick_x;
            yaw = Math.abs(raw) < STICK_DEADZONE ? 0.0 : raw;
        }

        if (Math.abs(axial) < 1e-4 && Math.abs(lateral) < 1e-4
                && Math.abs(yaw) < 1e-4) {
            stopDrive();
            driveYawCmd = 0.0;
            return;
        }

        drive(axial, lateral, yaw);
        driveYawCmd = yaw;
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
            imuReady = true;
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
            return 0.0;
        }
        try {
            return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        } catch (RuntimeException e) {
            imuError = describe(e);
            return 0.0;
        }
    }

    /** Heading since Y was pressed, CCW positive, wrapped to +/-180. */
    private double gridHeadingDeg() {
        if (!gridReady) {
            return 0.0;
        }
        return wrap180(imuYawDeg() - gridYawZeroDeg);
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
            cachedStatus = limelight.getStatus();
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
     * alliance filter is still applied, so the bumpers never offer the other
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
    // STRATEGY A -- BY SIZE
    // ---------------------------------------------------------------------
    // Biggest apparent area first. Area grows as the tag gets closer, so this
    // is effectively "nearest tag first". Use it when you want the robot to
    // go for the tag it can see best.
    //
    // ta comes straight from the Limelight and is NOT normalised here, so
    // only the ORDER matters, never the absolute number.
    private static final String ORDER_NAME = "A - by size (largest area first)";

    private static void orderTargets(List<LLTarget> targets) {
        Collections.sort(targets, new Comparator<LLTarget>() {
            @Override
            public int compare(LLTarget a, LLTarget b) {
                return Double.compare(b.area, a.area);   // biggest first
            }
        });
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
    // AIM
    // =====================================================================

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
        double error = target.txnc;
        aimError = error;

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

    private void handleButtons(LLResult raw) {
        // The drive controls are handled first, on purpose: turning must be
        // armable/disarmable and flippable even when the camera is down,
        // otherwise a broken Limelight would leave the robot with no way to
        // stop it or correct it.
        if (gamepad1.y && !prevY) {
            turnEnabled = !turnEnabled;
            if (turnEnabled) {
                // Arming anchors the grid to the heading the robot held just
                // before the press (tracked every loop while disarmed), so
                // "forward" is the direction it was last facing. It stays put
                // until the next arm.
                if (!imuReady) {
                    initImu();          // one retry, in case it was still booting
                }
                gridYawZeroDeg = lastHeadingValid ? lastDisarmedHeadingDeg : imuYawDeg();
                gridReady = imuReady;
                lastMoveMs = System.currentTimeMillis();
                idleBoost = false;
                aimRateValid = false;   // start the aim from rest
                pulseUntilMs = 0;
            } else {
                gridReady = false;
                stopDrive();
            }
            System.out.println(String.format(
                    "[Target] %s  grid zero %.1f  frame %s",
                    turnEnabled ? "ARMED" : "disarmed",
                    gridYawZeroDeg, driveFrameLabel()));
        }
        prevY = gamepad1.y;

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
            teamRed = !teamRed;
            heldTargets = null;             // old pick belongs to the other team
            if (idGate >= 0 && (idGate < teamMin() || idGate > teamMax())) {
                idGate = -1;                // gate pointed at the other team
            }
            System.out.println("[Target] team -> " + teamName()
                    + "  ids " + teamMin() + "-" + teamMax());
        }
        prevDpadRight = gamepad1.dpad_right;

        if (!limelightReady) {
            return;
        }

        if (gamepad1.dpad_up && !prevDpadUp) {
            changePipeline(1);
        }
        if (gamepad1.dpad_down && !prevDpadDown) {
            changePipeline(-1);
        }
        // Bumpers step the ID gate: RB forward, LB back. The raw frame is
        // passed in so the cycle can offer the IDs that are actually in view.
        if (gamepad1.right_bumper && !prevRightBumper) {
            cycleGate(raw, 1);
        }
        if (gamepad1.left_bumper && !prevLeftBumper) {
            cycleGate(raw, -1);
        }
        if (gamepad1.b && !prevB) {
            limelight.reloadPipeline();
            System.out.println("[Target] reload pipeline " + pipeline);
        }
        if (gamepad1.x && !prevX) {
            heldTargets = null;
            System.out.println("[Target] held target dropped");
        }
        if (gamepad1.a && !prevA) {
            limelight.stop();
            limelight.start();
            System.out.println("[Target] stream restarted");
        }

        prevDpadUp      = gamepad1.dpad_up;
        prevDpadDown    = gamepad1.dpad_down;
        prevLeftBumper  = gamepad1.left_bumper;
        prevRightBumper = gamepad1.right_bumper;
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevX = gamepad1.x;
    }

    private void changePipeline(int delta) {
        pipeline = (pipeline + delta + PIPELINE_COUNT) % PIPELINE_COUNT;
        limelight.pipelineSwitch(pipeline);
        heldTargets = null;
        System.out.println("[Target] pipeline " + pipeline);
    }

    // ---------------------------------------------------------------------
    // Telemetry + log
    // ---------------------------------------------------------------------

    private void show(LLResult raw, List<LLTarget> ordered, LLTarget chosen,
                      double turn, double applied) {
        telemetry.addData("Limelight", limelightReady
                ? "OK  " + limelightSource
                : "NOT READY " + limelightError);

        // The drive line is deliberately near the top: it is the state that
        // decides whether the robot can move.
        telemetry.addData("Turn", driveReady
                ? String.format("%s (Y)  sign %+d  cmd %+.3f%s",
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
        // snapping (raw -> snapped when the snap actually moved it), and the
        // magnitude. A "89->90" here is the snap doing its job.
        telemetry.addData("Drive", driveReady
                ? String.format("%s  stick %s  mag %.2f",
                driveFrameLabel(),
                stickSnapped
                        ? String.format("%.0f->%.0f", stickRawAngleDeg, stickAngleDeg)
                        : String.format("%.0f", stickAngleDeg),
                stickMag)
                : "-");

        // Discovery only: the configured motors that are not part of the
        // drivetrain (shooter, intake, ...). Nothing here is powered.
        telemetry.addData("Aux motors", auxMotorSummary);

        telemetry.addData("Intake", intakeMotor == null
                ? "missing"
                : (intakeOn ? "ON (LT)" : "off (LT)"));
        telemetry.addData("Shooter", shooterMotor == null
                ? "missing"
                : String.format("%s (hold RT)  fly %.2f  feed %.2f  %.0f rpm",
                shootState,
                shootState == ShootState.IDLE ? 0.0 : SHOOTER_POWER,
                shootState == ShootState.FEEDING ? FEED_POWER : 0.0,
                shooterRpm));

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

        telemetry.addData("Team", String.format(
                "%s  ids %d-%d  (D-pad right)  %d in view",
                teamName(), teamMin(), teamMax(),
                visibleIds(raw, teamMin(), teamMax()).size()));

        // The gate, and every ID that is actually in view. When those two
        // disagree, "Target: none" is the gate working, not a camera fault.
        telemetry.addData("Gate", String.format(
                "%s  (visible %s)  LB/RB to change",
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

        telemetry.addData("Target", String.format(
                "%s  tx %+.1f  ty %+.1f  ta %.4f  range %s",
                chosen.label, chosen.tx, chosen.ty, chosen.area,
                fmtRange(chosen.rangeM)));

        telemetry.addData("Aim", String.format(
                "err %+.1f  rate %+.0f dps  pred %+.1f  turn %+.3f",
                aimError, aimRateDps, aimPredicted, turn));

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
            sb.append(String.format("#%d %.3f", t.id, t.area));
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
                "[Target] %s | pipe=%d tags=%d team=%s gate=%s chosen=%s turn=%.3f sign=%+d %s%s",
                ORDER_NAME,
                raw.getPipelineIndex(),
                visibleIds(raw, teamMin(), teamMax()).size(),
                teamName(),
                idGate < 0 ? "any" : "#" + idGate,
                chosen == null ? "none" : chosen.label,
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
        double stalenessMs;    // age of the frame this came from
    }
}

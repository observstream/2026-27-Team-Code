package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * Autonomous for the team robot, built the same way as the goBILDA StarterBotAuto:
 * a "state machine" that launches first and then drives away.
 *
 * The StarterBot measures distance with its drive motor encoders. Our drive motor encoder
 * ports are used by the odometry pods, so this auto measures distance with the odometry instead.
 * That means the odometry must be calibrated first (see tuning/TuningOpModes, steps 1-8).
 * Until it is, this auto still launches but skips the driving.
 *
 * Controls during INIT:  X = blue alliance, B = red alliance
 *
 * All positions are measured from where the robot starts:
 *   x = inches forward, y = inches to the LEFT, heading = degrees turned to the left.
 *
 * Things marked TODO need real numbers from the robot / the field.
 */
@Config
@Autonomous(name = "TeamAuto", group = "Team")
public class TeamAuto extends OpMode {

    // ---------------- Configuration ----------------

    // Seconds to sit still before doing anything (to stay out of a partner's way).
    public static double START_DELAY_S = 0;

    /*
     * Launcher speed in encoder ticks per second. We only feed when the launcher is spinning
     * at least LAUNCHER_MIN_VELOCITY, so every shot leaves at a good speed.
     * These match the front shot in the teleop. The turret must be facing front at Init.
     */
    public static double LAUNCHER_TARGET_VELOCITY = 1900;
    public static double LAUNCHER_MIN_VELOCITY = 1800;
    public static double LAUNCH_SECONDS = 9;    // how long to keep launching

    // TODO: measure these on the field. Where to drive after launching.
    public static double DRIVE_FORWARD_IN = 12;
    // Sideways move after driving forward. Blue goes right, red mirrors it and goes left.
    public static double STRAFE_IN = 24;

    public static double DRIVE_SPEED = 0.5;     // 0-1, top speed while driving to a spot
    public static double ROTATE_SPEED = 0.3;    // 0-1, top speed for turning

    /*
     * How hard the robot pushes toward its target. Power = error * gain, limited by the speeds
     * above. Too low: stops short. Too high: wobbles back and forth around the target.
     */
    public static double DRIVE_GAIN = 0.08;     // power per inch of error
    public static double TURN_GAIN = 1.5;       // power per radian of error

    public static double POSITION_TOLERANCE_IN = 1.0;
    public static double HEADING_TOLERANCE_DEG = 3.0;
    public static double HOLD_SECONDS = 0.5;    // stay on target this long before moving on
    public static double MOVE_TIMEOUT_S = 5.0;  // give up on a move after this long

    // ---------------- Variables ----------------

    private MecanumDrive drive;
    private boolean isRed = false;
    private boolean odometryReady;

    // autoTimer times the whole auto, stateTimer times the current step,
    // driveTimer counts how long we have been on target.
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime driveTimer = new ElapsedTime();

    /*
     * The steps of the auto, in order. The robot is always in exactly one of these.
     * Each time through loop() we run only the code for the current step, and move
     * to the next step when it is finished.
     */
    private enum AutonomousState {
        WAIT,
        LAUNCH,
        DRIVE_FORWARD,
        STRAFE,
        COMPLETE
    }

    private AutonomousState autonomousState;

    /*
     * This code runs ONCE when the driver hits INIT.
     */
    @Override
    public void init() {
        autonomousState = AutonomousState.WAIT;

        // The odometry starts at x = 0, y = 0, heading = 0: everything is measured from here.
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        odometryReady = ThreeDeadWheelLocalizer.isCalibrated();

        telemetry.addData("Status", "Initialized");
    }

    /*
     * This code runs REPEATEDLY after the driver hits INIT, but before they hit START.
     */
    @Override
    public void init_loop() {
        if (gamepad1.x) isRed = false;
        if (gamepad1.b) isRed = true;

        telemetry.addData("Build", BuildInfo.STAMP);
        telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
        telemetry.addLine("X = blue, B = red. Press Play when ready.");
        if (!odometryReady) {
            telemetry.addLine("WARNING: odometry is not calibrated. This auto will launch but NOT drive.");
        }
    }

    /*
     * This code runs ONCE when the driver hits START.
     */
    @Override
    public void start() {
        autoTimer.reset();
        stateTimer.reset();
    }

    /*
     * This code runs REPEATEDLY after the driver hits START but before they hit STOP.
     */
    @Override
    public void loop() {
        // Read the odometry pods once every loop so the robot always knows where it is.
        drive.updatePoseEstimate();

        switch (autonomousState) {
            case WAIT:
                if (stateTimer.seconds() >= START_DELAY_S) {
                    nextState(AutonomousState.LAUNCH);
                }
                break;
            case LAUNCH:
                launch(true);
                if (stateTimer.seconds() > LAUNCH_SECONDS) {
                    launch(false);
                    nextState(odometryReady ? AutonomousState.DRIVE_FORWARD : AutonomousState.COMPLETE);
                }
                break;
            case DRIVE_FORWARD:
                if (driveTo(DRIVE_FORWARD_IN, 0, 0, DRIVE_SPEED)) {
                    nextState(AutonomousState.STRAFE);
                }
                break;
            case STRAFE:
                // y is positive to the LEFT, so blue (going right) uses a negative number.
                if (driveTo(DRIVE_FORWARD_IN, isRed ? STRAFE_IN : -STRAFE_IN, 0, DRIVE_SPEED)) {
                    nextState(AutonomousState.COMPLETE);
                }
                break;
            case COMPLETE:
                stopDriving();
                telemetry.addLine(odometryReady
                        ? "Auto Complete!"
                        : "Launched. Driving skipped: odometry is not calibrated.");
                break;
        }

        /*
         * This telemetry is outside the switch statement, so it runs every loop
         * no matter which step the robot is on.
         */
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("AutoState", autonomousState);
        telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
        telemetry.addData("Position", "x %.1f in, y %.1f in, heading %.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
        telemetry.addData("Launcher speed", "%.0f", drive.launcherOne.getVelocity());
        telemetry.addData("Time", "%.1f", autoTimer.seconds());
    }

    /*
     * This code runs ONCE after the driver hits STOP.
     */
    @Override
    public void stop() {
        if (drive != null) {
            launch(false);
            stopDriving();
        }
    }

    /** Moves to the next step and restarts the timers that belong to a single step. */
    void nextState(AutonomousState next) {
        stopDriving();
        autonomousState = next;
        stateTimer.reset();
        driveTimer.reset();
    }

    /**
     * Spins up the launcher, and feeds game pieces into it only while it is up to speed.
     * @param input true to launch, false to stop the launcher and the feed.
     */
    void launch(boolean input) {
        if (input) {
            drive.launcherOne.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            drive.launcherOne.setPower(0);
        }

        double feedPower = (input && drive.launcherOne.getVelocity() > LAUNCHER_MIN_VELOCITY) ? -1.0 : 0;
        drive.intakeOne.setPower(feedPower);
        drive.intakeTwo.setPower(feedPower);
        drive.intakeThree.setPower(feedPower);
    }

    /**
     * Drives toward a spot on the field and holds it. Call this every loop until it returns true.
     * @param x inches forward of the starting position
     * @param y inches to the left of the starting position
     * @param headingDeg degrees turned left from the starting direction
     * @param speed From 0-1
     * @return "true" once the robot has stayed on target for HOLD_SECONDS, or the move
     * has taken longer than MOVE_TIMEOUT_S. "false" otherwise.
     */
    boolean driveTo(double x, double y, double headingDeg, double speed) {
        Pose2d pose = drive.localizer.getPose();

        /*
         * The error is how far we still have to go. The odometry gives it in field directions,
         * but the wheels need it in robot directions (forward / left), so we turn it
         * by the robot's heading.
         */
        Vector2d errorField = new Vector2d(x - pose.position.x, y - pose.position.y);
        Vector2d errorRobot = pose.heading.inverse().times(errorField);
        double headingError = AngleUnit.normalizeRadians(
                Math.toRadians(headingDeg) - pose.heading.toDouble());

        double forward = Range.clip(errorRobot.x * DRIVE_GAIN, -speed, speed);
        double left = Range.clip(errorRobot.y * DRIVE_GAIN, -speed, speed);
        double turn = Range.clip(headingError * TURN_GAIN, -ROTATE_SPEED, ROTATE_SPEED);

        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, left), turn));

        /*
         * If we are not on target yet, keep resetting the driveTimer. It can only count up
         * past HOLD_SECONDS once we have reached the target and stayed there.
         */
        boolean onTarget = errorField.norm() < POSITION_TOLERANCE_IN
                && Math.abs(Math.toDegrees(headingError)) < HEADING_TOLERANCE_DEG;
        if (!onTarget) {
            driveTimer.reset();
        }

        return driveTimer.seconds() > HOLD_SECONDS || stateTimer.seconds() > MOVE_TIMEOUT_S;
    }

    void stopDriving() {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }
}

package org.firstinspires.ftc.teamcode.opmodes.calibrate;

import org.firstinspires.ftc.teamcode.drive.OdometryDrive;
import org.firstinspires.ftc.teamcode.drive.PodMath;
import org.firstinspires.ftc.teamcode.opmodes.RobotFactory;

import java.util.Locale;

/*
 * Checks the three odometry pods and the gyro by having a student push the robot by hand.
 * Nothing drives. It reports what it finds and changes nothing by itself.
 *
 *   Push forward: both forward pods must count UP.
 *   Push left:    the sideways pod must count UP.
 *   Turn left:    the gyro must read about +90 degrees.
 */
public final class CheckOdometryPods extends CalibrationOpMode {
    /** A pod has to count at least this far to be judged; a real 2 foot push is many thousands. */
    private static final int MIN_TICKS = 1000;

    private enum State { PUSH_FORWARD, PUSH_LEFT, TURN_LEFT, REPORT }

    private OdometryDrive drive;
    private State state;
    private int startForward1;
    private int startForward2;
    private int startSideways;
    private double startHeading;
    private int forward1Moved;
    private int forward2Moved;
    private int sidewaysMoved;
    private double turned;

    @Override
    protected void setUp() {
        drive = RobotFactory.drive(RobotFactory.hardware(hardwareMap), settings, calibration);
    }

    @Override
    protected void showInstructions() {
        telemetry.addLine("You will push the robot by hand. The robot will not drive.");
        telemetry.addLine("1. Put the robot on the floor with about 3 feet of room in front and to its left.");
        telemetry.addLine("2. Press START.");
        showLive();
    }

    @Override
    protected void begin() {
        drive.setCoast(true);   // let the wheels roll so the robot is easy to push
        state = State.PUSH_FORWARD;
        mark();
    }

    /** Remembers where everything is now, so the next push is measured from here. */
    private void mark() {
        startForward1 = drive.forwardPod1Ticks();
        startForward2 = drive.forwardPod2Ticks();
        startSideways = drive.sidewaysPodTicks();
        startHeading = drive.heading();
    }

    @Override
    protected void run() {
        boolean next = buttons.pressed("a", gamepad1.a);
        switch (state) {
            case PUSH_FORWARD:
                telemetry.addLine("STEP 1 of 3: push the robot straight FORWARD about 2 feet.");
                telemetry.addLine("Then press A.");
                showLive();
                if (next) {
                    forward1Moved = drive.forwardPod1Ticks() - startForward1;
                    forward2Moved = drive.forwardPod2Ticks() - startForward2;
                    mark();
                    state = State.PUSH_LEFT;
                }
                break;
            case PUSH_LEFT:
                telemetry.addLine("STEP 2 of 3: push the robot straight to its LEFT about 2 feet.");
                telemetry.addLine("Then press A.");
                showLive();
                if (next) {
                    sidewaysMoved = drive.sidewaysPodTicks() - startSideways;
                    mark();
                    state = State.TURN_LEFT;
                }
                break;
            case TURN_LEFT:
                telemetry.addLine("STEP 3 of 3: turn the robot a quarter turn to the LEFT");
                telemetry.addLine("(counter-clockwise, seen from above). Then press A.");
                showLive();
                if (next) {
                    turned = drive.heading() - startHeading;
                    state = State.REPORT;
                }
                break;
            default:
                report();
                break;
        }
    }

    private void showLive() {
        telemetry.addData("Forward pod 1 (rightFront port)", drive.forwardPod1Ticks() - startForward1);
        telemetry.addData("Forward pod 2 (leftFront port)", drive.forwardPod2Ticks() - startForward2);
        telemetry.addData("Sideways pod (leftBack port)", drive.sidewaysPodTicks() - startSideways);
        telemetry.addData("Gyro heading", "%.1f degrees", drive.heading() - startHeading);
    }

    private void report() {
        telemetry.addData("Forward pod 1", podVerdict(forward1Moved, "forwardPod1Reversed",
                settings.forwardPod1Reversed, "rightFront"));
        telemetry.addData("Forward pod 2", podVerdict(forward2Moved, "forwardPod2Reversed",
                settings.forwardPod2Reversed, "leftFront"));
        telemetry.addData("Sideways pod", podVerdict(sidewaysMoved, "sidewaysPodReversed",
                settings.sidewaysPodReversed, "leftBack"));
        telemetry.addData("Gyro", gyroVerdict());
        telemetry.addLine("Fix anything marked PROBLEM, reinstall, and run this program again.");
    }

    private String podVerdict(int moved, String settingName, boolean reversedNow, String port) {
        switch (PodMath.verdict(moved, MIN_TICKS)) {
            case OK:
                return "OK (+" + moved + ")";
            case BACKWARD:
                return "PROBLEM: counted backward (" + moved + "). In TeamSettings write "
                        + settingName + " = " + !reversedNow + ";";
            default:
                return "PROBLEM: did not count (" + moved + "). Check that the pod touches the "
                        + "floor and its cable is in the encoder port of the " + port + " motor.";
        }
    }

    private String gyroVerdict() {
        String read = String.format(Locale.US, "%.0f degrees", turned);
        if (turned > 60 && turned < 120) {
            return "OK (" + read + ")";
        }
        if (turned < -60 && turned > -120) {
            return "PROBLEM: read " + read + ", which is backward. Fix logoFacingDirection and "
                    + "usbFacingDirection in MecanumDrive.java to match how the Control Hub is mounted.";
        }
        return "PROBLEM: read " + read + ", expected about 90. Fix logoFacingDirection and "
                + "usbFacingDirection in MecanumDrive.java to match how the Control Hub is mounted.";
    }

    @Override
    protected void halt() {
        drive.stop();
    }
}

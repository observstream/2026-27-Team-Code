package org.firstinspires.ftc.teamcode.opmodes.calibrate;

import org.firstinspires.ftc.teamcode.drive.OdometryDrive;
import org.firstinspires.ftc.teamcode.opmodes.RobotFactory;

/*
 * Runs each drive wheel on its own so a person can check two things:
 *   - did the wheel that was named actually spin?
 *   - did it roll forward?
 *
 * It changes nothing by itself. (The robot cannot check this on its own: the drive motors'
 * encoder ports are used by the odometry pods.)
 */
public final class CheckMotorDirections extends CalibrationOpMode {
    private static final double PULSE_SECONDS = 1.5;
    private static final double PAUSE_SECONDS = 1.0;
    private static final double PULSE_POWER = 0.3;

    private OdometryDrive drive;
    private int index;
    private double phaseStart;
    private boolean pulsing;

    @Override
    protected void setUp() {
        drive = RobotFactory.drive(RobotFactory.hardware(hardwareMap), settings, calibration);
    }

    @Override
    protected void showInstructions() {
        telemetry.addLine("Each drive wheel will spin FORWARD by itself, one at a time.");
        telemetry.addLine("1. Put the robot ON BLOCKS so the wheels are off the ground.");
        telemetry.addLine("2. Watch each wheel as its name comes up.");
        telemetry.addLine("3. Press START.");
    }

    @Override
    protected void begin() {
        index = 0;
        startPulse();
    }

    private void startPulse() {
        pulsing = true;
        phaseStart = getRuntime();
        drive.setMotorPower(index, PULSE_POWER);
    }

    @Override
    protected void run() {
        if (index < drive.motorCount()) {
            double elapsed = getRuntime() - phaseStart;
            if (pulsing) {
                telemetry.addLine("NOW SPINNING: " + drive.motorName(index) + "  (should roll FORWARD)");
                if (elapsed > PULSE_SECONDS) {
                    drive.stop();
                    pulsing = false;
                    phaseStart = getRuntime();
                }
            } else {
                telemetry.addLine("Next wheel coming up...");
                if (elapsed > PAUSE_SECONDS) {
                    index++;
                    if (index < drive.motorCount()) {
                        startPulse();
                    }
                }
            }
            return;
        }
        telemetry.addLine("Done. The order was: front left, front right, back left, back right.");
        telemetry.addLine("If a wheel rolled BACKWARD, or a different wheel spun than the one "
                + "named, fix the drive motor lines in MecanumDrive.java (the hardwareMap.get and "
                + "setDirection lines) and reinstall.");
        telemetry.addLine("Run this program again to check.");
    }

    @Override
    protected void halt() {
        drive.stop();
    }
}

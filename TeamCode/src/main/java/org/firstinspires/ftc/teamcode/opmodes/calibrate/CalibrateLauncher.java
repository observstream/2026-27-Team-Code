package org.firstinspires.ftc.teamcode.opmodes.calibrate;

import org.firstinspires.ftc.teamcode.DriveCodeCommon;
import org.firstinspires.ftc.teamcode.calibration.Calibration;
import org.firstinspires.ftc.teamcode.calibration.CalibrationMath;
import org.firstinspires.ftc.teamcode.mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.opmodes.RobotFactory;

/*
 * Measures this robot's real launcher top speed, with no student input.
 *
 * The speed control needs to know the real top speed to hold the target speed steadily between
 * shots. It also shows whether any launch speed in the code asks for more than the motor can do.
 */
public final class CalibrateLauncher extends CalibrationOpMode {
    private static final double SPIN_UP_SECONDS = 2.5;
    private static final double SAMPLE_SECONDS = 1.5;

    private enum State { MEASURING, REVIEW, DONE }

    private Launcher launcher;
    private State state;
    private double total;
    private int samples;
    private double measured;
    private String note;

    @Override
    protected void setUp() {
        launcher = new Launcher(RobotFactory.hardware(hardwareMap).launcherOne, settings);
    }

    @Override
    protected void showInstructions() {
        telemetry.addLine("The launcher will spin at FULL power for about 4 seconds.");
        telemetry.addLine("1. EMPTY the robot. Nothing may be in the launcher.");
        telemetry.addLine("2. Keep hands clear.");
        telemetry.addLine("3. Use a fully charged battery.");
        telemetry.addLine("4. Press START.");
    }

    @Override
    protected void begin() {
        state = State.MEASURING;
        total = 0;
        samples = 0;
        note = null;
    }

    @Override
    protected void run() {
        switch (state) {
            case MEASURING:
                launcher.setRawPower(1);
                telemetry.addData("Launcher", "%.0f ticks/s", launcher.velocity());
                if (getRuntime() > SPIN_UP_SECONDS) {
                    total += launcher.velocity();
                    samples++;
                }
                if (getRuntime() > SPIN_UP_SECONDS + SAMPLE_SECONDS) {
                    launcher.setRawPower(0);
                    measured = samples == 0 ? 0 : total / samples;
                    state = State.REVIEW;
                }
                break;
            case REVIEW:
                review();
                break;
            default:
                telemetry.addLine(note);
                break;
        }
    }

    private void review() {
        telemetry.addData("Top speed", "%.0f ticks/s", measured);
        telemetry.addData("Launch speed in TeamSettings", "%.0f ticks/s", settings.launcherTargetVelocity);
        showTeleopSpeed("front", DriveCodeCommon.FRONT_LAUNCH_VELOCITY);
        showTeleopSpeed("side", DriveCodeCommon.SIDE_LAUNCH_VELOCITY);
        showTeleopSpeed("back", DriveCodeCommon.BACK_LAUNCH_VELOCITY);
        if (!CalibrationMath.isPlausibleMaxVelocity(measured, settings.launcherTargetVelocity)) {
            telemetry.addLine("That top speed is not believable for a healthy launcher. Check the "
                    + "encoder cable on the launcher motor, the battery, and that nothing is rubbing.");
            telemetry.addLine("B: close without saving.");
        } else {
            telemetry.addData("Speed control gain (F)", "%.2f (now %.2f)",
                    CalibrationMath.launcherF(measured, launcher.feedforwardGain()),
                    launcher.feedforwardGain());
            telemetry.addLine("A: save.   B: cancel.");
            if (buttons.pressed("a", gamepad1.a)) {
                calibration.set(Calibration.LAUNCHER_MAX_VELOCITY, Math.rint(measured));
                note = save() ? "Launcher top speed saved." : "The value was NOT saved.";
                state = State.DONE;
            }
        }
        if (buttons.pressed("b", gamepad1.b)) {
            note = "Cancelled. Nothing was changed.";
            state = State.DONE;
        }
    }

    /** Driver control has its own launch speeds. Warn about any the motor cannot reach. */
    private void showTeleopSpeed(String direction, double velocity) {
        telemetry.addData("Driver control " + direction + " shot", "%.0f ticks/s%s", velocity,
                velocity >= measured ? "  <-- FASTER THAN THE LAUNCHER CAN SPIN" : "");
    }

    @Override
    protected void halt() {
        launcher.setRawPower(0);
    }
}

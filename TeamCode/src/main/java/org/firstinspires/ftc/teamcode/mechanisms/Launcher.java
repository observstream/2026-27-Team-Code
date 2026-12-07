package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.calibration.Calibration;
import org.firstinspires.ftc.teamcode.calibration.CalibrationMath;
import org.firstinspires.ftc.teamcode.settings.RobotDefaults;

/** The launcher wheel, held at a target speed by the motor's built-in velocity control. */
public final class Launcher {
    private final DcMotorEx motor;
    private final double targetVelocity;
    private boolean rawMode = false;

    public Launcher(DcMotorEx motor, RobotDefaults settings) {
        this.motor = motor;
        this.targetVelocity = settings.launcherTargetVelocity;
    }

    /**
     * Tells the launcher motor's speed control this robot's real top speed, once it has been
     * measured by "Calibrate: Launcher". Until then the motor keeps its built-in settings.
     * MecanumDrive calls this, so driver control and autonomous behave the same.
     */
    public static void applyCalibration(DcMotorEx motor, Calibration calibration) {
        double maxVelocity = calibration.get(Calibration.LAUNCHER_MAX_VELOCITY);
        if (maxVelocity <= 0) {
            return;
        }
        PIDFCoefficients now = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                now.p, now.i, now.d, CalibrationMath.launcherF(maxVelocity, now.f)));
    }

    /** The feedforward gain (F) the motor's speed control is using right now. */
    public double feedforwardGain() {
        return motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER).f;
    }

    public void set(boolean on) {
        if (rawMode) {
            rawMode = false;
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (on) {
            motor.setVelocity(targetVelocity);
        } else {
            motor.setPower(0);   // let the wheel coast down
        }
    }

    /** Drives the motor with raw power and no speed control. Only for measuring its top speed. */
    public void setRawPower(double power) {
        if (!rawMode) {
            rawMode = true;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        motor.setPower(power);
    }

    /** Current wheel speed in encoder ticks per second. */
    public double velocity() {
        return motor.getVelocity();
    }
}

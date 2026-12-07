package org.firstinspires.ftc.teamcode.drive;

import com.acmerobotics.roadrunner.ftc.Encoder;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.ThreeDeadWheelLocalizer;
import org.firstinspires.ftc.teamcode.auto.Step;
import org.firstinspires.ftc.teamcode.calibration.Calibration;
import org.firstinspires.ftc.teamcode.mechanisms.ConfigError;
import org.firstinspires.ftc.teamcode.settings.RobotDefaults;

import java.util.Locale;

/*
 * Autonomous driving for the team robot, using the odometry pods and the Control Hub gyro.
 *
 * drive() measures distance with the two forward-facing pods, strafe() with the sideways pod.
 * Both use the gyro to keep the robot pointing the same way while it moves. turn() steers by
 * the gyro. The drive motors' own encoders are not used: their ports hold the pods.
 *
 * The motors, pods and gyro come from MecanumDrive.java, so there is one place that names them.
 *
 * Wheel order everywhere: front left, front right, back left, back right.
 */
public final class OdometryDrive implements Drive, MotorCheck {
    private enum Mode { IDLE, DRIVE, STRAFE, TURN }

    private static final String[] WHEEL_NAMES = {
            "front left wheel", "front right wheel", "back left wheel", "back right wheel"};

    private final RobotDefaults settings;
    private final Calibration calibration;
    private final DcMotorEx[] motors;
    private final Encoder forwardPod1;
    private final Encoder forwardPod2;
    private final Encoder sidewaysPod;
    private final IMU gyro;
    private final Settle settle = new Settle();

    private Mode mode = Mode.IDLE;
    private double startForwardTicks;
    private double startLeftTicks;
    private double targetInches;
    private double maxPower;
    private double targetHeading = 0;
    private double lastErrorInches;

    public OdometryDrive(MecanumDrive robot, RobotDefaults settings, Calibration calibration) {
        this.settings = settings;
        this.calibration = calibration;
        if (!(robot.localizer instanceof ThreeDeadWheelLocalizer)) {
            throw new ConfigError("Autonomous driving needs the three odometry pods, but "
                    + "MecanumDrive is set up with a different localizer.");
        }
        ThreeDeadWheelLocalizer pods = (ThreeDeadWheelLocalizer) robot.localizer;
        forwardPod1 = pods.par0;
        forwardPod2 = pods.par1;
        sidewaysPod = pods.perp;

        motors = new DcMotorEx[] {robot.leftFront, robot.rightFront, robot.leftBack, robot.rightBack};
        setCoast(false);

        gyro = robot.lazyImu.get();
        gyro.resetYaw();
    }

    /** Degrees turned since INIT; left is positive. */
    public double heading() {
        return gyro.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public int forwardPod1Ticks() {
        return forwardPod1.getPositionAndVelocity().position;
    }

    public int forwardPod2Ticks() {
        return forwardPod2.getPositionAndVelocity().position;
    }

    public int sidewaysPodTicks() {
        return sidewaysPod.getPositionAndVelocity().position;
    }

    /** True lets the wheels roll freely so the robot can be pushed by hand; false makes them brake. */
    public void setCoast(boolean coast) {
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(coast
                    ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    private double forwardTicks() {
        return (forwardPod1Ticks() + forwardPod2Ticks()) / 2.0;
    }

    @Override
    public void begin(Step move, double nowSeconds) {
        settle.reset();
        startForwardTicks = forwardTicks();
        startLeftTicks = sidewaysPodTicks();
        switch (move.type) {
            case DRIVE:
                mode = Mode.DRIVE;
                targetInches = move.amount;
                maxPower = move.speedOr(settings.driveSpeed);
                break;
            case STRAFE:
                mode = Mode.STRAFE;
                targetInches = move.amount;
                maxPower = move.speedOr(settings.driveSpeed);
                break;
            default:
                mode = Mode.TURN;
                targetHeading = Heading.wrap(targetHeading + move.amount);
                maxPower = move.speedOr(settings.turnSpeed);
                break;
        }
        lastErrorInches = targetInches;
    }

    @Override
    public boolean update(double nowSeconds) {
        if (mode == Mode.IDLE) {
            return true;
        }
        double headingError = Heading.error(targetHeading, heading());

        if (mode == Mode.TURN) {
            double turn = Heading.turnPower(headingError, settings.turnGain, settings.turnMinPower,
                    maxPower, settings.turnToleranceDegrees);
            setPowers(MecanumMath.wheelPowers(0, 0, turn));
            return settle.update(turn == 0, nowSeconds, settings.moveSettleSeconds);
        }

        boolean strafing = mode == Mode.STRAFE;
        double travelledInches = strafing
                ? PodMath.inches(sidewaysPodTicks() - startLeftTicks,
                        MecanumDrive.PARAMS.inPerTick, calibration.get(Calibration.STRAFE_SCALE))
                : PodMath.inches(forwardTicks() - startForwardTicks,
                        MecanumDrive.PARAMS.inPerTick, calibration.get(Calibration.DRIVE_SCALE));
        lastErrorInches = targetInches - travelledInches;

        double along = MecanumMath.approachPower(lastErrorInches, settings.driveGain,
                strafing ? settings.strafeMinPower : settings.driveMinPower,
                maxPower, settings.moveToleranceInches);
        // Keep pointing the same way while moving, so the robot does not curve off course.
        double steer = DriveMath.clamp(headingError * settings.headingHoldGain,
                -settings.headingHoldMaxPower, settings.headingHoldMaxPower);

        boolean onTarget = along == 0;
        setPowers(onTarget
                ? new double[4]
                : MecanumMath.wheelPowers(strafing ? 0 : along, strafing ? along : 0, steer));
        return settle.update(onTarget, nowSeconds, settings.moveSettleSeconds);
    }

    private void setPowers(double[] powers) {
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(powers[i]);
        }
    }

    @Override
    public void stop() {
        mode = Mode.IDLE;
        setPowers(new double[4]);
    }

    // ---- MotorCheck: used by the motor direction check ----

    @Override
    public int motorCount() {
        return 4;
    }

    @Override
    public String motorName(int index) {
        return WHEEL_NAMES[index];
    }

    @Override
    public void setMotorPower(int index, double power) {
        mode = Mode.IDLE;
        for (int i = 0; i < 4; i++) {
            motors[i].setPower(i == index ? power : 0);
        }
    }

    @Override
    public String status() {
        return String.format(Locale.US,
                "heading %.1f, target %.1f | %s, %.1f in to go | pods forward %d and %d, sideways %d",
                heading(), targetHeading, mode,
                mode == Mode.DRIVE || mode == Mode.STRAFE ? lastErrorInches : 0.0,
                forwardPod1Ticks(), forwardPod2Ticks(), sidewaysPodTicks());
    }
}

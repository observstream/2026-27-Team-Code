package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous
public class BasicBlueAuto extends LinearOpMode {
    static final long START_DELAY_MS = 15000;       // wait before doing anything
    static final double LAUNCH_VELOCITY = 1900;     // ticks per second, turret facing front
    static final double LAUNCH_TOLERANCE = 100;     // "up to speed" when within this
    static final double SPIN_UP_TIMEOUT_S = 3.0;    // feed anyway after this long
    static final long FEED_MS = 8000;

    @Override
    public void runOpMode() {
        // Set up the hardware during Init so config problems show up before the match starts
        Pose2d initialPose = new Pose2d(0, 63, Math.toRadians(90));
        MecanumDrive drive = new MecanumDrive(hardwareMap,initialPose);
        waitForStart();
        sleep(START_DELAY_MS);

        // Spin the launcher up and wait until it is at speed before feeding
        drive.launcherOne.setVelocity(LAUNCH_VELOCITY);
        ElapsedTime spinUp = new ElapsedTime();
        while (opModeIsActive()
                && spinUp.seconds() < SPIN_UP_TIMEOUT_S
                && Math.abs(drive.launcherOne.getVelocity() - LAUNCH_VELOCITY) > LAUNCH_TOLERANCE) {
            telemetry.addData("Launcher speed", "%.0f", drive.launcherOne.getVelocity());
            telemetry.update();
            idle();
        }

        drive.intakeOne.setPower(-1.0);
        drive.intakeThree.setPower(-1.0);
        drive.intakeTwo.setPower(-1.0);
        sleep(FEED_MS);
        drive.intakeOne.setPower(0);
        drive.intakeThree.setPower(0);
        drive.intakeTwo.setPower(0);
        drive.launcherOne.setPower(0);

        drive.leftBack.setPower(1.0);
        drive.leftFront.setPower(1.0);
        drive.rightBack.setPower(1.0);
        drive.rightFront.setPower(1.0);
        sleep(350);
        drive.leftBack.setPower(-1.0);
        drive.leftFront.setPower(1.0);
        drive.rightBack.setPower(1.0);
        drive.rightFront.setPower(-1.0);
        sleep(1000);
        drive.leftBack.setPower(0);
        drive.leftFront.setPower(0);
        drive.rightBack.setPower(0);
        drive.rightFront.setPower(0);
    }
}

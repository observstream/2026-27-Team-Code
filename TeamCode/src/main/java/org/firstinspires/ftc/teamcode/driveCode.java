package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class driveCode extends DriveCodeCommon {


    @Override
    public void runOpMode() {
        // Set up the hardware during Init so config problems show up before the match starts
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        LIGHTS(drive);
        telemetry.addData("Build", BuildInfo.STAMP);
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            drives(drive);
            intake(drive);
            shooter(drive);

            telemetry.addData("Turret position", drive.turret.getCurrentPosition());
            telemetry.addData("Launcher speed", "%.0f", drive.launcherOne.getVelocity());
            telemetry.update();
        }
    }
}

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Run this once (and again only if the lights or the Prism are changed).
 * It saves the team lights into the Prism's permanent memory so they come on at power-up.
 */
@TeleOp(name = "Save Lights Boot Default", group = "Setup")
public class SaveLightsBootDefault extends DriveCodeCommon {

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        telemetry.addLine("Press Play to save the lights as the power-on default.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        LIGHTS(drive);
        saveLightsAsBootDefault(drive);

        telemetry.addLine("Saved. You can press Stop.");
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }
}

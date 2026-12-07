package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;

/*
 * Shows which build of the code is on the robot.
 *
 * It adds an op mode to the TeleOp list whose NAME is the build stamp, for example
 * "Build Dec 07 16:10 (86f18fb)": when the code was built and the git commit it was built from.
 * If that name did not change after an update, the robot is still running the old code.
 * You do not need to run it, but running it shows the same information as telemetry.
 */
public final class BuildInfo extends LinearOpMode {
    /** For example "Dec 07 16:10 (86f18fb)". */
    public static final String STAMP = BuildConfig.BUILD_TIME + " (" + BuildConfig.GIT_COMMIT + ")";

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        manager.register(new OpModeMeta.Builder()
                .setName("Build " + STAMP)
                .setGroup("Build")
                .setFlavor(OpModeMeta.Flavor.TELEOP)
                .build(), BuildInfo.class);
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        while (opModeInInit() || opModeIsActive()) {
            telemetry.addData("Built", BuildConfig.BUILD_TIME);
            telemetry.addData("Git commit", BuildConfig.GIT_COMMIT);
            telemetry.update();
            idle();
        }
    }
}

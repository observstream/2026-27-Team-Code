package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.teamcode.TeamSettings;
import org.firstinspires.ftc.teamcode.auto.Routine;
import org.firstinspires.ftc.teamcode.opmodes.calibrate.CalibrateDistance;
import org.firstinspires.ftc.teamcode.opmodes.calibrate.CalibrateLauncher;
import org.firstinspires.ftc.teamcode.opmodes.calibrate.CalibrationViewEdit;
import org.firstinspires.ftc.teamcode.opmodes.calibrate.CheckMotorDirections;
import org.firstinspires.ftc.teamcode.opmodes.calibrate.CheckOdometryPods;
import org.firstinspires.ftc.teamcode.settings.RobotDefaults;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

/*
 * Decides which programs appear on the Driver Station from TeamSettings: one autonomous program
 * for every routine the team wrote, plus the calibration programs.
 */
public final class Registrar {
    private Registrar() { }

    static final String GROUP = "Team";
    static final String CALIBRATION_GROUP = "Team Calibration";
    /** The driver-control program the Driver Station lines up after an auto finishes. */
    static final String TELEOP = "driveCode";

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        RobotDefaults settings;
        try {
            settings = new TeamSettings();
        } catch (Throwable problem) {
            String message = problem.getMessage() == null ? problem.toString() : problem.getMessage();
            manager.register(meta("SETTINGS ERROR", GROUP, OpModeMeta.Flavor.AUTONOMOUS, null),
                    new SettingsErrorOpMode(message));
            return;
        }

        manager.register(tool("Check: Motor Directions"), new CheckMotorDirections());
        manager.register(tool("Check: Odometry Pods"), new CheckOdometryPods());
        manager.register(tool("Calibrate: Drive Distance"), new CalibrateDistance(false));
        manager.register(tool("Calibrate: Strafe Distance"), new CalibrateDistance(true));
        manager.register(tool("Calibrate: Launcher"), new CalibrateLauncher());
        manager.register(tool("Calibration: View and Edit"), new CalibrationViewEdit());

        List<Routine> routines = settings.routines();
        Set<String> used = new HashSet<>();
        for (int i = 0; i < routines.size(); i++) {
            String name = routines.get(i).name == null ? "" : routines.get(i).name.trim();
            String display = "Auto: " + (name.isEmpty() ? "(no name)" : name);
            // The Driver Station needs every program to have its own name.
            while (!used.add(display)) {
                display += " (" + (i + 1) + ")";
            }
            manager.register(meta(display, GROUP, OpModeMeta.Flavor.AUTONOMOUS, TELEOP), new RoutineAuto(i));
        }
    }

    /** Calibration programs are listed under TeleOp so they are never cut off by the auto timer. */
    private static OpModeMeta tool(String name) {
        return meta(name, CALIBRATION_GROUP, OpModeMeta.Flavor.TELEOP, null);
    }

    private static OpModeMeta meta(String name, String group, OpModeMeta.Flavor flavor,
                                   String teleopToPreselect) {
        OpModeMeta.Builder builder = new OpModeMeta.Builder()
                .setName(name)
                .setGroup(group)
                .setFlavor(flavor);
        if (teleopToPreselect != null) {
            builder.setTransitionTarget(teleopToPreselect);
        }
        return builder.build();
    }
}

package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.calibration.Calibration;
import org.firstinspires.ftc.teamcode.calibration.CalibrationStore;
import org.firstinspires.ftc.teamcode.drive.OdometryDrive;
import org.firstinspires.ftc.teamcode.settings.RobotDefaults;

import java.io.File;

/** Builds the robot's hardware for the routines and calibration programs, and finds the calibration file. */
public final class RobotFactory {
    private RobotFactory() { }

    /** Where this robot keeps its calibration. It is outside the app, so reinstalling keeps it. */
    public static File calibrationFile() {
        return new File(AppUtil.FIRST_FOLDER, "TeamCalibration.txt");
    }

    public static CalibrationStore.Loaded loadCalibration() {
        return CalibrationStore.load(calibrationFile());
    }

    /** The robot's motors, servos, pods and gyro, as set up in MecanumDrive.java. */
    public static MecanumDrive hardware(HardwareMap map) {
        return new MecanumDrive(map, new Pose2d(0, 0, 0));
    }

    public static OdometryDrive drive(MecanumDrive robot, RobotDefaults settings, Calibration calibration) {
        return new OdometryDrive(robot, settings, calibration);
    }

    /**
     * Telemetry that shows on the Driver Station and on FTC Dashboard, so the programs can be
     * read from a laptop too. Safe to call on every init: it never wraps twice.
     */
    public static Telemetry withDashboard(Telemetry telemetry) {
        if (telemetry instanceof MultipleTelemetry) {
            return telemetry;
        }
        return new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }
}

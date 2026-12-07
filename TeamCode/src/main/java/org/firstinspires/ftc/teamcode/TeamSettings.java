package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.settings.RobotDefaults;

/*
 * ============================ YOUR TEAM'S SETTINGS ============================
 *
 * This is the file to edit for autonomous. The driver-control code is in DriveCodeCommon.java.
 *
 * NUMBERS: to change a setting, write its name, an equals sign, and the new value, as in the
 * examples below. Any setting you do not write here keeps its default (see RobotDefaults.java).
 *
 * AUTOS: each routine("Name", ...) is one autonomous program on the Driver Station, listed as
 * "Auto: Name". The steps run from top to bottom. You can reorder them, delete them, or add more.
 *
 *   drive(inches)         forward is positive, backward is negative
 *   turn(degrees)         left (counter-clockwise) is positive, right is negative
 *   strafe(inches)        left is positive, right is negative
 *   launch(seconds)       spin up the launcher and feed it
 *   intakeOn() / intakeOff()
 *   launcherOn() / launcherOff()    spin up early, while driving
 *   waitSeconds(seconds)
 *   Add .speed(0.3) after a move to run just that move slower or faster (0 to 1).
 *
 * The turret is not moved by a routine: point it to the front before pressing Init.
 *
 * FIRST TIME SETUP: run these once, in this order. They are on the Driver Station under
 * TeleOp, in the "Team Calibration" group. Each one tells you what to do on screen.
 *   1. Check: Motor Directions      every wheel must roll forward
 *   2. Check: Odometry Pods         every pod must count the right way, and the gyro too
 *   3. Calibrate: Drive Distance    the robot drives 48 inches; you measure what it really did
 *   4. Calibrate: Strafe Distance   the same, sideways
 *   5. Calibrate: Launcher          measures the launcher's real top speed
 * "Calibration: View and Edit" shows the saved numbers. They are kept on the Control Hub.
 *
 * After any change to this file: reinstall the app on the robot.
 */
public class TeamSettings extends RobotDefaults {
    {
        // ---- Launcher ----
        launcherTargetVelocity = 1900;   // encoder ticks per second
        launcherMinVelocity = 1800;      // only feed above this speed

        // ---- Driving ----
        driveSpeed = 0.5;                // 0 to 1

        // ---- Autos ----
        // TODO: these two routines are the mecanum starter kit's, copied as a starting point.
        // They have NOT been checked on this robot. Walk through each one slowly on the field
        // and fix the distances and turns.

        // "Hive Up" start: intake against the wall, one tile toward the Garden from the Hive tile,
        // touching the line next to the Hive tile (tile B1 at the B1/C1 line).
        routine("Hive Up",
                launcherOn(),            // spin up right away, so it is at speed by the time we aim
                drive(-6),               // back off the wall so the robot has room to turn
                turn(-25),               // turn right to point at the Hive
                launch(5),               // launch the 4 preloaded Pollen
                launcherOff(),
                turn(-65),               // keep turning right, so the front faces the side wall
                strafe(7),               // slide left until the robot's side touches the starting wall
                intakeOn(),
                drive(29),               // drive along the wall into the Garden corner, sweeping up Pollen
                waitSeconds(3),          // keep collecting
                drive(-8),               // 8 in off the side wall, to clear the Flower on the way back
                strafe(-79).speed(0.8),  // slide right, along the side wall, to the near edge of parking (A5)
                drive(7),                // up to the side wall, just inside the parking tile
                intakeOff());

        // "Hive Down" start: intake against the far wall in tile C6, touching the C6/D6 line.
        routine("Hive Down",
                waitSeconds(8.5),        // let the other robot finish first
                launcherOn(),            // spin up for the last 1.5 seconds of the wait
                waitSeconds(1.5),
                launch(5),               // launch the 4 preloaded Pollen
                launcherOff(),
                drive(-12),              // back off the wall, clear of the Flower on the B6/C6 line
                strafe(52).speed(0.8));  // slide left to the side wall, onto the far edge of parking (A5),
                                         // opposite the Hive Up robot
    }
}

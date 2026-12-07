package org.firstinspires.ftc.teamcode.settings;

/** What kind of drivetrain a robot has. It decides which steps a routine may use. */
public enum Kit {
    /** One drive motor per side. Cannot strafe. */
    TANK,
    /** Four mecanum wheels. Can strafe. This is the team robot. */
    MECANUM
}

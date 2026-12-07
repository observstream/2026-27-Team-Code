package org.firstinspires.ftc.teamcode.drive;

/** Lets the motor direction check run each drive motor on its own. */
public interface MotorCheck {
    int motorCount();

    /** Which wheel this is, in plain words, such as "front left wheel". */
    String motorName(int index);

    /** Runs one motor and stops the others. */
    void setMotorPower(int index, double power);
}

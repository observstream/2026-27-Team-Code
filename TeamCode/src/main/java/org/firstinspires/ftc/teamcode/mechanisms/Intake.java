package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/*
 * The three intake servos. intakeOne and intakeThree collect; intakeTwo feeds the launcher.
 * This matches driver control, where Y runs intakeOne and intakeThree and the right trigger
 * runs intakeTwo.
 */
public final class Intake {
    private final CRServo collectA;
    private final CRServo collectB;
    private final CRServo feeder;

    public Intake(MecanumDrive robot) {
        collectA = robot.intakeOne;
        collectB = robot.intakeThree;
        feeder = robot.intakeTwo;
        set(0, 0);
    }

    /**
     * @param collectPower -1 to 1 for intakeOne and intakeThree
     * @param feedPower    -1 to 1 for intakeTwo
     */
    public void set(double collectPower, double feedPower) {
        collectA.setPower(collectPower);
        collectB.setPower(collectPower);
        feeder.setPower(feedPower);
    }
}

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;


@Config
public class DriveCodeCommon extends LinearOpMode{



    // Turret positions in encoder ticks. Zero is wherever the turret sits when Init is pressed.
    public static int TURRET_TICKS_PER_REV = 1479;
    public static int TURRET_FRONT = 0;
    public static int TURRET_RIGHT = -355;
    public static int TURRET_BACK = 739;
    public static int TURRET_LEFT = 355;

    // Launcher speed (ticks per second) for each turret direction. Tune on the robot.
    public static double FRONT_LAUNCH_VELOCITY = 1900;
    public static double SIDE_LAUNCH_VELOCITY = 3200;
    // Not tuned yet: there was no back shot before, so this starts at the front speed.
    public static double BACK_LAUNCH_VELOCITY = 1900;

    double speed = 1.0;
    boolean turretManual = true;


    @Override
    public void runOpMode() throws InterruptedException {
    }

    public void LIGHTS(MecanumDrive drive){
        drive.lights.clearAllAnimations();

        drive.lights.setStripLength(24);
        PrismAnimations.Solid solid = new PrismAnimations.Solid(Color.BLUE);
        solid.setBrightness(100);
        solid.setIndexes(0, 23);           // first LED to last LED
        drive.lights.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);
    }

    /**
     * Saves the current lights as what the Prism shows when it powers on.
     * This writes to the Prism's permanent memory, so only run it from SaveLightsBootDefault,
     * not at the start of every match.
     */
    public void saveLightsAsBootDefault(MecanumDrive drive){
        drive.lights.saveCurrentAnimationsToArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        drive.lights.setDefaultBootArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        drive.lights.enableDefaultBootArtboard(true);
    }
    public void drives(MecanumDrive drive){
        if (gamepad1.right_bumper) {
            speed = 0.5;
        } else {
            speed = 1.0;
        }
        drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(
                        -gamepad1.left_stick_y*speed,
                        -gamepad1.left_stick_x*speed
                ),
                -gamepad1.right_stick_x*speed
        ));
    }

    /*
     * The three intake servos move balls up to the launcher.
     *   Right trigger: all three run, to load balls all the way up
     *   Y:             only intakeOne and intakeThree run, to collect without feeding the launcher
     *   X:             all three run backward, to spit balls out
     */
    public void intake(MecanumDrive drive){
        double oneAndThree = 0;
        double two = 0;
        if(gamepad2.right_trigger_pressed){
            oneAndThree = -1.0;
            two = -1.0;
        }
        else if(gamepad2.x){
            oneAndThree = 0.5;
            two = 0.5;
        }
        else if(gamepad2.y){
            oneAndThree = -1.0;
        }
        drive.intakeOne.setPower(oneAndThree);
        drive.intakeThree.setPower(oneAndThree);
        drive.intakeTwo.setPower(two);
    }
    /**
     * Launcher speed for where the turret is pointing right now.
     * Picks whichever direction (front, side or back) the turret is closest to,
     * so there is always a speed no matter where the turret is.
     */
    public double launchVelocityFor(int turretTicks){
        int half = TURRET_TICKS_PER_REV / 2;
        // Wrap to one turn, -half..half, so extra full turns don't matter
        int wrapped = Math.floorMod(turretTicks + half, TURRET_TICKS_PER_REV) - half;
        int fromFront = Math.abs(wrapped);
        int side = Math.abs(TURRET_LEFT);
        if (fromFront < side / 2) {
            return FRONT_LAUNCH_VELOCITY;
        } else if (fromFront > (side + half) / 2) {
            return BACK_LAUNCH_VELOCITY;
        }
        return SIDE_LAUNCH_VELOCITY;
    }

    public void shooter(MecanumDrive drive){
        if(gamepad2.left_trigger > 0.5){
            drive.launcherOne.setVelocity(launchVelocityFor(drive.turret.getCurrentPosition()));
        } else if (gamepad2.x) {
            drive.launcherOne.setVelocity(-500);
        } else{
            drive.launcherOne.setPower(0.0);
        }
        // Integer.MIN_VALUE means "no preset button pressed"
        int presetTarget = Integer.MIN_VALUE;
        if (gamepad2.dpad_up) {
            presetTarget = TURRET_FRONT;
        } else if (gamepad2.dpad_down) {
            presetTarget = TURRET_BACK;
        } else if (gamepad2.dpad_right) {
            presetTarget = TURRET_RIGHT;
        } else if (gamepad2.dpad_left) {
            presetTarget = TURRET_LEFT;
        }

        if (presetTarget != Integer.MIN_VALUE) {
            // target first, then mode, then power: order matters
            drive.turret.setTargetPosition(presetTarget);
            drive.turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            drive.turret.setPower(0.4);
            turretManual = false;
        } else if (gamepad2.left_stick_x > 0.5) {
            drive.turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive.turret.setPower(-0.3);
            turretManual = true;
        } else if (gamepad2.left_stick_x < -0.5) {
            drive.turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive.turret.setPower(0.3);
            turretManual = true;
        } else if (turretManual) {
            // stick just released: hold where it is
            drive.turret.setTargetPosition(drive.turret.getCurrentPosition());
            drive.turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            drive.turret.setPower(0.4);
            turretManual = false;
        }
        // no final else: leaving it alone lets it keep moving to the preset
        /*if (gamepad2.left_bumper){
            drive.hood.setPosition(drive.hood.getPosition() - .1);
        } else if (gamepad2.right_bumper) {
            drive.hood.setPosition(drive.hood.getPosition()+1);
        }*/
    }
}
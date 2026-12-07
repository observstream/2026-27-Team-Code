package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.auto.RobotActions;
import org.firstinspires.ftc.teamcode.settings.RobotDefaults;

/** The launcher and intakes working together during autonomous. */
public final class Mechanisms implements RobotActions {
    private final RobotDefaults settings;
    private final Launcher launcher;
    private final Intake intake;
    private boolean feeding = false;

    public Mechanisms(MecanumDrive robot, RobotDefaults settings) {
        this.settings = settings;
        this.launcher = new Launcher(robot.launcherOne, settings);
        this.intake = new Intake(robot);
    }

    @Override
    public void apply(boolean launcherOn, boolean feed, boolean intakeOn) {
        launcher.set(launcherOn);
        feeding = FeedLogic.shouldFeed(feed, launcher.velocity(), settings.launcherMinVelocity);
        // While feeding, the collecting servos run too, to push elements up to the feeder.
        boolean collecting = intakeOn || feeding;
        intake.set(collecting ? settings.intakeCollectPower : 0,
                feeding ? settings.intakeFeedPower : 0);
    }

    @Override
    public void stop() {
        launcher.set(false);
        intake.set(0, 0);
        feeding = false;
    }

    public double launcherVelocity() {
        return launcher.velocity();
    }

    public boolean isFeeding() {
        return feeding;
    }
}

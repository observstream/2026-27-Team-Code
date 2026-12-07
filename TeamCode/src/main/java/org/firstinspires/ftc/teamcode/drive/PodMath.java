package org.firstinspires.ftc.teamcode.drive;

/** Odometry pod arithmetic, kept free of hardware so it can be tested on a laptop. */
public final class PodMath {
    private PodMath() { }

    /**
     * Inches the robot really moved for a number of pod ticks.
     *
     * @param inchesPerTick the pod's size from MecanumDrive.PARAMS.inPerTick
     * @param scale         this robot's saved correction; 1 means no correction. A robot that
     *                      was asked for 48 inches and went 46 gets a scale of 48/46, so the
     *                      same ticks count as fewer inches and it drives further next time.
     */
    public static double inches(double ticks, double inchesPerTick, double scale) {
        return ticks * inchesPerTick / scale;
    }

    /** What a pod did during a hand-push test. */
    public enum Verdict { OK, BACKWARD, NOT_MOVING }

    /** Judges a pod from how many ticks it counted while the robot was pushed the positive way. */
    public static Verdict verdict(int ticksMoved, int minTicks) {
        if (ticksMoved >= minTicks) {
            return Verdict.OK;
        }
        return ticksMoved <= -minTicks ? Verdict.BACKWARD : Verdict.NOT_MOVING;
    }
}

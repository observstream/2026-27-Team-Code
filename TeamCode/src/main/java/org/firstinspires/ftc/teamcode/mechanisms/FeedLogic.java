package org.firstinspires.ftc.teamcode.mechanisms;

/** The decisions behind launching, kept free of hardware so they can be tested on a laptop. */
public final class FeedLogic {
    private FeedLogic() { }

    /** Feed only when asked to and the launcher wheel is fast enough for a full-power shot. */
    public static boolean shouldFeed(boolean feedRequested, double launcherVelocity, double minVelocity) {
        return feedRequested && launcherVelocity > minVelocity;
    }
}

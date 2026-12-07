package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class PodMathTest {

    @Test
    public void ticksBecomeInches() {
        assertEquals(48, PodMath.inches(24000, 0.002, 1.0), 1e-9);
        assertEquals(-12, PodMath.inches(-6000, 0.002, 1.0), 1e-9);
    }

    @Test
    public void aRobotThatFellShortCountsFewerInchesSoItDrivesFurther() {
        // Asked for 48, really went 46: the saved scale is 48/46.
        double scale = 48.0 / 46.0;
        // The ticks that used to read as 48 inches now read as 46, the true distance.
        assertEquals(46, PodMath.inches(24000, 0.002, scale), 1e-9);
    }

    @Test
    public void podVerdicts() {
        assertEquals(PodMath.Verdict.OK, PodMath.verdict(15000, 1000));
        assertEquals(PodMath.Verdict.BACKWARD, PodMath.verdict(-15000, 1000));
        assertEquals(PodMath.Verdict.NOT_MOVING, PodMath.verdict(12, 1000));
        assertEquals(PodMath.Verdict.NOT_MOVING, PodMath.verdict(-12, 1000));
    }
}

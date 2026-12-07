package org.firstinspires.ftc.teamcode.drive;

/** Unit conversions for driving, kept free of hardware so they can be tested on a laptop. */
public final class DriveMath {
    private DriveMath() { }

    public static final double MM_PER_INCH = 25.4;

    /** Encoder ticks the wheel turns through to roll this many inches. */
    public static double inchesToTicks(double inches, double wheelDiameterMm, double ticksPerRev) {
        double wheelCircumferenceInches = wheelDiameterMm * Math.PI / MM_PER_INCH;
        return inches / wheelCircumferenceInches * ticksPerRev;
    }

    public static double ticksToInches(double ticks, double wheelDiameterMm, double ticksPerRev) {
        double wheelCircumferenceInches = wheelDiameterMm * Math.PI / MM_PER_INCH;
        return ticks / ticksPerRev * wheelCircumferenceInches;
    }

    public static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}

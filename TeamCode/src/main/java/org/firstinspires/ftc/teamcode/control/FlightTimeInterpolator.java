package org.firstinspires.ftc.teamcode.control;

/** Fixed-hood flight time in seconds, fitted to measurements from 35.8 to 80 inches. */
public final class FlightTimeInterpolator {
    private FlightTimeInterpolator() { }

    public static double atDistance(double distanceInches) {
        if (!Double.isFinite(distanceInches) || distanceInches < 0) return Double.NaN;
        // A virtual range can fall below the square-root domain during refinement.
        return Math.sqrt(Math.max(0.0, 0.0147803 * distanceInches - 0.302522));
    }
}

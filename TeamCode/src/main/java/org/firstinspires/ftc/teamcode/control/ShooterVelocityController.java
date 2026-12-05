package org.firstinspires.ftc.teamcode.control;

/**
 * Proportional velocity feedback plus static and velocity feedforward.
 * Ported from FTC-Decode-v3's Flywheel.calculatePow() in ShooterUtil.kt.
 * Velocities are encoder ticks per second. Motor power ranges from -1 to 1.
 */
public final class ShooterVelocityController {
    public static final double DEFAULT_KP = 0.003;
    public static final double DEFAULT_KS = 0.05;
    public static final double DEFAULT_KV = 0.000357;

    private ShooterVelocityController() { }

    public static double calculate(double targetVelocity, double currentVelocity,
                                   double kP, double kS, double kV) {
        return calculate(targetVelocity, currentVelocity, kP, kS, kV, 1.0);
    }

    /** Applies the reference-to-battery voltage ratio before limiting motor power. */
    public static double calculate(double targetVelocity, double currentVelocity,
                                   double kP, double kS, double kV, double voltageScale) {
        return calculate(targetVelocity, currentVelocity, kP, kS, kV, voltageScale, false);
    }

    /** An active stop uses velocity feedback at exactly zero TPS. */
    public static double calculate(double targetVelocity, double currentVelocity,
                                   double kP, double kS, double kV, double voltageScale,
                                   boolean regulateZeroTarget) {
        if (!Double.isFinite(targetVelocity) || !Double.isFinite(currentVelocity)
                || !Double.isFinite(kP) || !Double.isFinite(kS) || !Double.isFinite(kV)
                || !Double.isFinite(voltageScale) || voltageScale <= 0.0
                || (Math.abs(targetVelocity) < 1.0 && !(regulateZeroTarget && targetVelocity == 0.0))) {
            return 0.0;
        }

        double error = targetVelocity - currentVelocity;
        double feedforward = kV * targetVelocity + kS * Math.signum(targetVelocity);
        double power = (feedforward + kP * error) * voltageScale;
        return Math.max(-1.0, Math.min(1.0, power));
    }
}

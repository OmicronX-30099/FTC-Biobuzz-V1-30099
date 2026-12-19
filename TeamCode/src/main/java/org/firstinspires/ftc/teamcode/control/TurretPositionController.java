package org.firstinspires.ftc.teamcode.control;

/** Software PD position control with friction compensation ramped down near the target. */
public final class TurretPositionController {
    private TurretPositionController() { }

    /**
     * Angles are turret degrees, velocity is turret degrees/second, and output is motor power.
     * D acts on measured velocity to avoid a derivative kick when changing the target.
     */
    public static double calculate(double targetDegrees, double currentDegrees,
                                   double velocityDegreesPerSecond, double kP, double kD,
                                   double kS, double frictionRampDegrees, double deadbandDegrees,
                                   double maxPower, double voltage) {
        return calculate(targetDegrees, currentDegrees, velocityDegreesPerSecond, kP, kD, kS,
                frictionRampDegrees, deadbandDegrees, maxPower, voltage, 0, 0, 0);
    }

    public static double calculate(double targetDegrees, double currentDegrees,
                                   double velocityDegreesPerSecond, double kP, double kD,
                                   double kS, double frictionRampDegrees, double deadbandDegrees,
                                   double maxPower, double voltage, double targetRate,
                                   double kV, double movingFriction) {
        if (!Double.isFinite(targetRate) || !Double.isFinite(kV) || !Double.isFinite(movingFriction)
                || !Double.isFinite(targetDegrees) || !Double.isFinite(currentDegrees)
                || !Double.isFinite(velocityDegreesPerSecond) || !Double.isFinite(kP)
                || !Double.isFinite(kD) || !Double.isFinite(kS)
                || !Double.isFinite(frictionRampDegrees) || frictionRampDegrees <= 0
                || !Double.isFinite(deadbandDegrees) || deadbandDegrees < 0
                || !Double.isFinite(maxPower) || maxPower < 0
                || !Double.isFinite(voltage) || voltage <= 0) {
            return 0;
        }

        double error = targetDegrees - currentDegrees;
        if (targetRate == 0 && Math.abs(error) <= deadbandDegrees) return 0;

        double friction = kS * Math.signum(error)
                * Math.min(Math.abs(error) / frictionRampDegrees, 1.0);
        // Blend through zero to avoid a full friction step from small velocity noise.
        double blend = Math.min(Math.abs(targetRate) / 10.0, 1.0);
        friction += blend * (Math.signum(targetRate) * movingFriction - friction);
        double output = kP * error + kD * (targetRate - velocityDegreesPerSecond)
                + kV * targetRate + friction;
        return compensatedPower(output, maxPower, voltage);
    }

    public static double dampingPower(double velocity, double kD, double maxPower, double voltage) {
        if (!Double.isFinite(velocity) || !Double.isFinite(kD) || kD < 0
                || !Double.isFinite(maxPower) || maxPower < 0
                || !Double.isFinite(voltage) || voltage <= 0) return 0;
        return compensatedPower(-kD * velocity, maxPower, voltage);
    }

    private static double compensatedPower(double output, double maxPower, double voltage) {
        output *= 12.0 / Math.max(voltage, 1.0);
        double limit = Math.min(maxPower, 1.0);
        return Math.max(-limit, Math.min(limit, output));
    }
}

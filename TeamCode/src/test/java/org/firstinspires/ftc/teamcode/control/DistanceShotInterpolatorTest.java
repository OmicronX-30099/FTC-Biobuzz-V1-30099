package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.Subsystem.Turret.ShotCalibration;
import org.junit.Test;

import static org.junit.Assert.*;

public class DistanceShotInterpolatorTest {
    @Test
    public void preservesEveryMeasuredFlywheelVelocity() {
        double[] distances = {33, 35, 40, 45, 50, 55, 60, 70, 75, 80, 85};
        double[] velocities = {1320, 1340, 1360, 1380, 1380, 1400, 1440, 1480, 1540, 1620, 1740};
        for (int i = 0; i < distances.length; i++) {
            DistanceShotInterpolator.Shot shot = sample(distances[i]);
            assertNotNull(shot);
            assertEquals(velocities[i], shot.velocityTPS, 1e-9);
            assertFalse(shot.clamped);
        }
    }

    @Test
    public void interpolatesVelocitiesAndPreservesExistingHoodCurve() {
        DistanceShotInterpolator.Shot shot = sample(48);
        assertEquals(1380, shot.velocityTPS, 1e-9);
        assertEquals(0.25, shot.hoodPosition, 1e-12);
        shot = sample(57.5);
        assertEquals(1420, shot.velocityTPS, 1e-9);
        assertEquals(0.2025, shot.hoodPosition, 1e-12);
        shot = sample(72.5);
        assertEquals(1510, shot.velocityTPS, 1e-9);
        assertEquals(0.20, shot.hoodPosition, 1e-12);
    }

    @Test
    public void holdsBothCalibrationEndpoints() {
        DistanceShotInterpolator.Shot close = sample(Math.nextDown(33.0));
        assertEquals(1320, close.velocityTPS, 0);
        assertEquals(0.29, close.hoodPosition, 0);
        assertTrue(close.clamped);
        DistanceShotInterpolator.Shot far = sample(200);
        assertEquals(1740, far.velocityTPS, 0);
        assertEquals(0.20, far.hoodPosition, 0);
        assertTrue(far.clamped);
    }

    @Test
    public void rejectsInvalidDistanceAndBrokenLiveCalibrationTables() {
        assertNull(sample(Double.NaN));
        assertNull(sample(Double.POSITIVE_INFINITY));
        assertNull(sample(-1));
        assertNull(DistanceShotInterpolator.sample(50, null, new double[]{1, 2}, new double[]{0.2, 0.3}));
        assertNull(DistanceShotInterpolator.sample(50, new double[]{40, 60}, new double[]{1}, new double[]{0.2, 0.3}));
        assertNull(DistanceShotInterpolator.sample(50, new double[]{60, 40}, new double[]{1, 2}, new double[]{0.2, 0.3}));
        assertNull(DistanceShotInterpolator.sample(50, new double[]{40, 40}, new double[]{1, 2}, new double[]{0.2, 0.3}));
        assertNull(DistanceShotInterpolator.sample(50, new double[]{40, 60}, new double[]{1, -2}, new double[]{0.2, 0.3}));
        assertNull(DistanceShotInterpolator.sample(50, new double[]{40, 60}, new double[]{1, 2}, new double[]{0.2, 1.1}));
        assertNull(DistanceShotInterpolator.sample(50, new double[]{40, 60}, new double[]{1, Double.NaN}, new double[]{0.2, 0.3}));
    }

    private static DistanceShotInterpolator.Shot sample(double distance) {
        return DistanceShotInterpolator.sample(distance, ShotCalibration.DISTANCE_INCHES,
                ShotCalibration.VELOCITY_TPS, ShotCalibration.HOOD_POSITIONS);
    }

    @Test
    public void reusableOutputHandlesRangeChangesAndInvalidCalibrationWithoutStaleCommands() {
        DistanceShotInterpolator.Shot output = new DistanceShotInterpolator.Shot();
        double[] distances = {50, 60};
        double[] speeds = {1000, 1200};
        double[] hoods = {0.3, 0.4};
        assertTrue(DistanceShotInterpolator.sampleInto(70, distances, speeds, hoods, output));
        assertEquals(1200, output.velocityTPS, 0);
        assertTrue(output.clamped);
        assertTrue(DistanceShotInterpolator.sampleInto(55, distances, speeds, hoods, output));
        assertEquals(1100, output.velocityTPS, 0);
        assertEquals(0.35, output.hoodPosition, 1e-12);
        assertFalse(output.clamped);
        speeds[1] = Double.NaN;
        assertFalse(DistanceShotInterpolator.sampleInto(55, distances, speeds, hoods, output));
        assertTrue(Double.isNaN(output.velocityTPS));
        assertTrue(Double.isNaN(output.hoodPosition));
        speeds[1] = 1200;
        assertTrue(DistanceShotInterpolator.sampleInto(40, distances, speeds, hoods, output));
        assertEquals(1000, output.velocityTPS, 0);
        assertTrue(output.clamped);
        assertFalse(DistanceShotInterpolator.sampleInto(-1, distances, speeds, hoods, output));
        assertTrue(Double.isNaN(output.velocityTPS));
    }
}

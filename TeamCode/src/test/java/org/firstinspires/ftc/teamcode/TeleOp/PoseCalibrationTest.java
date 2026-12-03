package org.firstinspires.ftc.teamcode.TeleOp;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;
import org.junit.Test;

public class PoseCalibrationTest {
    private static final double FIELD_SPAN = 141.5;
    private static final double FRONT = 258.0 / 25.4;
    private static final double SIDE = 207.0 / 25.4;
    private static final double REAR = 190.0 / 25.4;
    private static final double TOLERANCE = 1e-9;

    @Test
    public void wallResetsUseTheContactFaceAndPreserveTheOtherCoordinate() {
        double[][] wallOffsets = {
            // Left, right, bottom, top for each cardinal heading.
            {REAR, FRONT, SIDE, SIDE}, // 0°
            {SIDE, SIDE, REAR, FRONT}, // 90°
            {FRONT, REAR, SIDE, SIDE}, // 180°
            {SIDE, SIDE, FRONT, REAR}, // 270°
        };
        for (int quadrant = 0; quadrant < wallOffsets.length; quadrant++) {
            double heading = Math.toRadians(quadrant * 90.0);
            // Localized heading reads 10° below the intended heading, including wraparound.
            double estimatedHeading = heading + Math.toRadians(350.0);
            double[] offsets = wallOffsets[quadrant];
            assertWallReset(13, 40, estimatedHeading, true, offsets[0], 40, heading);
            assertWallReset(129, 40, estimatedHeading, true, FIELD_SPAN - offsets[1], 40, heading);
            assertWallReset(100, 13, estimatedHeading, false, 100, offsets[2], heading);
            assertWallReset(100, 129, estimatedHeading, false, 100, FIELD_SPAN - offsets[3], heading);
        }
    }

    private static void assertWallReset(double x, double y, double estimatedHeading, boolean resetX,
                                        double expectedX, double expectedY, double expectedHeading) {
        Pose pose = PoseCalibration.Companion.snapToWalls(
                new Pose(x, y, estimatedHeading), resetX, !resetX);
        assertEquals(expectedX, pose.x(), TOLERANCE);
        assertEquals(expectedY, pose.y(), TOLERANCE);
        assertEquals(expectedHeading, pose.heading(), TOLERANCE);
    }
}

package org.firstinspires.ftc.teamcode.Subsystem.Turret;


/** Flywheel and hood calibration by distance from the selected goal, in inches. */
public final class ShotCalibration {
    private ShotCalibration() { }

    // Keep matching indices paired and distances strictly increasing when editing this table.
    // Hold the 40-inch hood position at shorter distances and retain the 58-inch hood breakpoint.
    // The 58-inch TPS is interpolated from the 55- and 60-inch measurements.
    public static volatile double[] DISTANCE_INCHES = {
            33, 35, 40, 45, 50, 55, 58, 60, 70, 75, 80, 85
    };
    public static volatile double[] VELOCITY_TPS = {
            1320, 1340, 1360, 1380, 1380, 1400, 1424, 1440, 1480, 1540, 1620, 1740
    };
    public static volatile double[] HOOD_POSITIONS = {
            0.29, 0.29, 0.29, 0.265, 0.24, 0.215, 0.20, 0.20, 0.20, 0.20, 0.20, 0.20
    };
}

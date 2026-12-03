package org.firstinspires.ftc.teamcode.Subsystem.Turret;


/** Flywheel and hood calibration by distance from the selected goal, in inches. */
public final class ShotCalibration {
    private ShotCalibration() { }

    // Keep matching indices paired and distances strictly increasing when editing this table.
    // The 58-inch row preserves the existing hood breakpoint, with TPS interpolated from 55 and 60.
    public static volatile double[] DISTANCE_INCHES = {
            40, 45, 50, 55, 58, 60, 70, 75, 80, 85
    };
    public static volatile double[] VELOCITY_TPS = {
            1380, 1380, 1380, 1380, 1392, 1400, 1440, 1480, 1500, 1520
    };
    public static volatile double[] HOOD_POSITIONS = {
            0.29, 0.265, 0.24, 0.215, 0.20, 0.20, 0.20, 0.20, 0.20, 0.20
    };
}

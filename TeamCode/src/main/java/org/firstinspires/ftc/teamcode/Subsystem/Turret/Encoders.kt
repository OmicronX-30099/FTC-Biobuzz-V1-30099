package org.firstinspires.ftc.teamcode.Subsystem.Turret

import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.teamcode.control.TurretEncoderTracker

object Encoders {
    data class Position(val degrees: Double, val ticks: Int)

    lateinit var absEncoder: AnalogInput
        private set
    lateinit var relEncoder: DcMotorEx
        private set
    private lateinit var tracker: TurretEncoderTracker
    private var fullScaleVolts = 3.3
    private var initialEstimate = 0.0
    private var restoredFromAuto = false
    private var lastAbsoluteReadNanos = 0L
    private var pendingCorrection = Double.NaN

    var trueDegrees = 0.0
        private set
    var velocityDegreesPerSecond = 0.0
        private set
    var absoluteVoltage = 0.0
        private set
    var absoluteMotorDegrees = 0.0
        private set
    var relativeDegreesAtCalibration = Double.NaN
        private set
    var absoluteDegreesAtCalibration = Double.NaN
        private set
    var calibrationErrorDegrees = Double.NaN
        private set
    var largestCalibrationErrorDegrees = 0.0
        private set
    var calibrationAccepted = false
        private set

    fun init(hardwareMap: HardwareMap, autonomousPosition: Position? = null) {
        absEncoder = hardwareMap.get(AnalogInput::class.java, TurretConfig.ABSOLUTE_ENCODER_NAME)
        relEncoder = hardwareMap.get(DcMotorEx::class.java, TurretConfig.RELATIVE_ENCODER_NAME)
        fullScaleVolts = TurretConfig.ABSOLUTE_FULL_SCALE_VOLTS
        require(fullScaleVolts.isFinite() && fullScaleVolts > 0)
        initialEstimate = TurretConfig.INITIAL_TURRET_ESTIMATE_DEG
        require(initialEstimate.isFinite())
        tracker = TurretEncoderTracker(
            TurretConfig.TICKS_PER_MOTOR_REV, TurretConfig.MOTOR_REVS_PER_TURRET_REV,
            TurretConfig.ABSOLUTE_ZERO_DEG, TurretConfig.ABSOLUTE_ENCODER_REVERSED,
            TurretConfig.RELATIVE_ENCODER_REVERSED
        )
        relativeDegreesAtCalibration = Double.NaN
        absoluteDegreesAtCalibration = Double.NaN
        calibrationErrorDegrees = Double.NaN
        largestCalibrationErrorDegrees = 0.0
        calibrationAccepted = false
        restoredFromAuto = autonomousPosition != null
        autonomousPosition?.let { tracker.seedRelative(it.degrees, it.ticks) }
        seedAtCurrentPosition()
    }

    fun seedAtCurrentPosition() {
        pendingCorrection = Double.NaN
        readAbsolute()
        val ticks = relEncoder.currentPosition
        if (!restoredFromAuto) tracker.seed(absoluteMotorDegrees, ticks, initialEstimate)
        trueDegrees = tracker.positionDegrees(ticks)
        velocityDegreesPerSecond = 0.0
    }

    fun capturePosition(): Position? {
        val ticks = relEncoder.currentPosition
        val degrees = tracker.positionDegrees(ticks)
        return if (degrees.isFinite()) Position(degrees, ticks) else null
    }

    @JvmOverloads
    fun update(recalibrateFromAbsolute: Boolean = false) {
        if (!recalibrateFromAbsolute) {
            pendingCorrection = Double.NaN
            calibrationAccepted = false
        }
        val ticks = relEncoder.currentPosition
        val now = System.nanoTime()
        if (now - lastAbsoluteReadNanos >= 100_000_000L) {
            readAbsolute()
            if (recalibrateFromAbsolute) {
                relativeDegreesAtCalibration = tracker.positionDegrees(ticks)
                absoluteDegreesAtCalibration = tracker.estimateDegrees(absoluteMotorDegrees,
                    relativeDegreesAtCalibration)
                calibrationErrorDegrees = absoluteDegreesAtCalibration - relativeDegreesAtCalibration
                if (calibrationErrorDegrees.isFinite() &&
                    kotlin.math.abs(calibrationErrorDegrees) > kotlin.math.abs(largestCalibrationErrorDegrees)) {
                    largestCalibrationErrorDegrees = calibrationErrorDegrees
                }
                // Reject small analog noise and isolated spikes before shifting the relative zero.
                val plausible = absoluteMotorDegrees in 0.0..360.0 &&
                    kotlin.math.abs(calibrationErrorDegrees) in 0.75..TurretConfig.BACKUP_MAX_CORRECTION_DEG
                calibrationAccepted = plausible &&
                    kotlin.math.abs(calibrationErrorDegrees - pendingCorrection) <= 0.5 &&
                    tracker.correctFromAbsolute(absoluteMotorDegrees, ticks, TurretConfig.BACKUP_MAX_CORRECTION_DEG)
                pendingCorrection = if (plausible && !calibrationAccepted) calibrationErrorDegrees else Double.NaN
            }
        }
        trueDegrees = tracker.positionDegrees(ticks)
        velocityDegreesPerSecond = tracker.velocityDegreesPerSecond(relEncoder.velocity)
    }

    /** Manual turn selection; only accept angles inside the configured turret travel. */
    fun shiftRevolution(direction: Int) {
        if (direction != -1 && direction != 1) return
        val ticks = relEncoder.currentPosition
        val corrected = tracker.positionDegrees(ticks) +
            direction * 360.0 / TurretConfig.MOTOR_REVS_PER_TURRET_REV
        if (corrected < TurretConfig.MIN_ANGLE_DEG || corrected > TurretConfig.MAX_ANGLE_DEG) return
        tracker.shiftRevolutions(direction)
        pendingCorrection = Double.NaN
        trueDegrees = tracker.positionDegrees(ticks)
    }

    private fun readAbsolute() {
        absoluteVoltage = absEncoder.voltage
        absoluteMotorDegrees = absoluteVoltage / fullScaleVolts * 360.0
        lastAbsoluteReadNanos = System.nanoTime()
    }
}

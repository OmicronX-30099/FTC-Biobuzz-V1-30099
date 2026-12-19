package org.firstinspires.ftc.teamcode.Subsystem.Turret

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.teamcode.Util.CurrAlliance
import org.firstinspires.ftc.teamcode.control.TurretAiming
import org.firstinspires.ftc.teamcode.control.TurretPositionController

object Turret {
    lateinit var turret: DcMotorEx
        private set
    private var battery: VoltageSensor? = null
    private var active = false
    private var backupSettled = false
    private var batteryVoltage = 12.0
    private var lastBatteryReadNanos = 0L
    var targetDegrees = 0.0
        private set
    var motorPower = 0.0
        private set
    var targetRateDegPerSec = 0.0
        private set

    @JvmOverloads
    fun init(hardwareMap: HardwareMap, autonomousPosition: Encoders.Position? = null) {
        active = false
        backupSettled = false
        turret = hardwareMap.get(DcMotorEx::class.java, TurretConfig.MOTOR_NAME)
        turret.power = 0.0
        turret.direction = if (TurretConfig.MOTOR_REVERSED) DcMotorSimple.Direction.REVERSE else DcMotorSimple.Direction.FORWARD
        turret.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        turret.zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
        // frDrive supplies the turret encoder signal; do not reset or command it here.
        Encoders.init(hardwareMap, autonomousPosition)
        battery = hardwareMap.voltageSensor.firstOrNull()
        batteryVoltage = 12.0
        lastBatteryReadNanos = 0L
        targetRateDegPerSec = 0.0
        targetDegrees = limitedTargetDegrees(Encoders.trueDegrees)
        motorPower = 0.0
    }

    fun start() {
        // Refresh after INIT in case the turret moved before START.
        Encoders.seedAtCurrentPosition()
        targetDegrees = limitedTargetDegrees(Encoders.trueDegrees)
        active = true
    }

    @JvmOverloads
    fun update(pose: Pose, aimOffsetDegrees: Double = 0.0,
               fieldVx: Double = 0.0, fieldVy: Double = 0.0, omega: Double = 0.0) {
        if (!active) return
        Encoders.update()
        updateBatteryVoltage()
        val current = Encoders.trueDegrees
        val goal = CurrAlliance.CurrAim
        val minAngle = TurretConfig.MIN_ANGLE_DEG
        val maxAngle = TurretConfig.MAX_ANGLE_DEG
        val safeAimOffsetDegrees = if (aimOffsetDegrees.isFinite()) aimOffsetDegrees else 0.0
        val target = TurretAiming.targetDegrees(
            pose.x(), pose.y(), pose.heading(), goal.x(), goal.y(), current, minAngle, maxAngle,
            TurretConfig.CLOCKWISE_POSITIVE, safeAimOffsetDegrees
        )
        val rate = if (target > minAngle && target < maxAngle) {
            TurretAiming.trackingRate(goal.x() - pose.x(), goal.y() - pose.y(),
                fieldVx, fieldVy, omega, TurretConfig.CLOCKWISE_POSITIVE)
        } else 0.0
        updateMotor(target, current, rate)
    }

    @JvmOverloads
    fun updateToDegrees(targetDegrees: Double, recalibrateFromAbsolute: Boolean = false) {
        if (!active) return
        Encoders.update(recalibrateFromAbsolute)
        updateBatteryVoltage()
        updateMotor(targetDegrees, Encoders.trueDegrees, backup = recalibrateFromAbsolute)
    }

    /** Resume control using the tracked revolution; parking must not re-seed near zero. */
    fun parkAtZero() {
        active = true
        updateToDegrees(0.0)
    }

    private fun updateBatteryVoltage() {
        val now = System.nanoTime()
        if (now - lastBatteryReadNanos >= 250_000_000L) {
            val measured = battery?.voltage ?: 12.0
            if (measured.isFinite() && measured > 0.0) batteryVoltage = measured
            lastBatteryReadNanos = now
        }
    }

    private fun updateMotor(target: Double, current: Double, rate: Double = 0.0, backup: Boolean = false) {
        targetDegrees = limitedTargetDegrees(target)
        targetRateDegPerSec = rate
        // Damp fast crossings. Once settled, ignore velocity noise until position drifts.
        val backupBand = if (backupSettled) 0.85 else 0.42
        val inBand = backup && kotlin.math.abs(targetDegrees - current) <= backupBand
        val velocity = Encoders.velocityDegreesPerSecond
        backupSettled = inBand && (backupSettled || kotlin.math.abs(velocity) <= 10.0)
        var power = when {
            backupSettled -> 0.0
            inBand -> TurretPositionController.dampingPower(
                velocity, TurretConfig.kD, TurretConfig.MAX_POWER, batteryVoltage)
            else -> TurretPositionController.calculate(
                targetDegrees, current, velocity,
                TurretConfig.kP, TurretConfig.kD, TurretConfig.kS,
                TurretConfig.FRICTION_RAMP_DEG, TurretConfig.DEADBAND_DEG,
                TurretConfig.MAX_POWER, batteryVoltage, rate, TurretConfig.kV, TurretConfig.MOVING_FRICTION
            )
        }
        if ((current <= TurretConfig.MIN_ANGLE_DEG && power < 0) ||
            (current >= TurretConfig.MAX_ANGLE_DEG && power > 0)) power = 0.0
        // Avoid repeated SDK commands at saturation/deadband without dropping small corrections.
        if (power != motorPower) turret.power = power
        motorPower = power
    }

    private fun limitedTargetDegrees(target: Double): Double =
        if (target.isFinite()) target.coerceIn(TurretConfig.MIN_ANGLE_DEG, TurretConfig.MAX_ANGLE_DEG)
        else target

    fun stop() {
        active = false
        targetRateDegPerSec = 0.0
        motorPower = 0.0
        if (::turret.isInitialized) turret.power = 0.0
    }
}

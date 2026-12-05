package org.firstinspires.ftc.teamcode.Subsystem

import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.Servo
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Flywheel
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Turret
import org.firstinspires.ftc.teamcode.Util.ServoPositions
import org.firstinspires.ftc.teamcode.Util.CurrAlliance
import org.firstinspires.ftc.teamcode.control.FlightTimeInterpolator
import org.firstinspires.ftc.teamcode.control.ShootingPosePrediction

object Shooter {
    enum class Mode { NORMAL, BACKUP, AUTO}

    private const val TURRET_TRANSLATION_LEAD_COMPENSATION_SECONDS = 0.1
    private const val MIN_GATE_DISTANCE_INCHES = 33.0
    private const val BLOCKED_SHOT_RUMBLE_MS = 100

    var sotmEnabled = true
        private set

    var mode = Mode.NORMAL
        private set
    var forceTurretZero = false

    lateinit var gate: Servo
        private set
    var gateOpen: Boolean = false
        private set
    var gateDistanceInches = Double.NaN
        private set
    val canOpenGate: Boolean
        get() = mode == Mode.BACKUP ||
            (gateDistanceInches.isFinite() && gateDistanceInches >= MIN_GATE_DISTANCE_INCHES)
    private var gateBumperWasPressed = false

    val hood: Servo get() = Flywheel.hood
    val shooter: DcMotorEx get() = Flywheel.shooter
    var autoFlywheel: Double = 0.0
    var autoHood: Double = 0.0
    private var regulateAutoStop = false
    var shooterPow: Double = 0.0
    var rawShooterVelocity: Double = 0.0
        private set
    var shooterVelocity: Double = 0.0
        private set
    var offPow: Double = 0.0
    var shotFlightTimeSeconds: Double = Double.NaN
        private set
    var predictedShotPose: Pose? = null
        private set
    @JvmOverloads
    fun init(hardwareMap: HardwareMap, initializeTurret: Boolean = true) {
        mode = Mode.NORMAL
        regulateAutoStop = false
        forceTurretZero = false
        sotmEnabled = true
        gate = hardwareMap.get(Servo::class.java, "gate")
        gate.direction = Servo.Direction.FORWARD
        Flywheel.init(hardwareMap)
        rawShooterVelocity = shooter.velocity
        Flywheel.resetVelocityFilter(rawShooterVelocity)
        shooterVelocity = if (rawShooterVelocity.isFinite()) rawShooterVelocity else 0.0
        if (initializeTurret) Turret.init(hardwareMap)
        gate.position = ServoPositions.GATE_CLOSED
        gateOpen = false
        gateDistanceInches = Double.NaN
        gateBumperWasPressed = false
        shooterPow = 0.0
        shotFlightTimeSeconds = Double.NaN
        predictedShotPose = null
    }
    fun start() {
        Turret.start()
    }

    fun toggleMode(newMode: Mode): Mode {
        mode = newMode
        return mode
    }

    fun toggleSotm(): Boolean {
        sotmEnabled = !sotmEnabled
        return sotmEnabled
    }

    fun setGate(open: Boolean) {
        val shouldOpen = open && canOpenGate
        if (shouldOpen == gateOpen) return
        gate.position = if (shouldOpen) ServoPositions.GATE_OPEN else ServoPositions.GATE_CLOSED
        gateOpen = shouldOpen
    }

    fun updateGateFromGamepad(gamepad: Gamepad) {
        val pressed = gamepad.left_bumper
        if (pressed && !gateBumperWasPressed && !canOpenGate &&
            gateDistanceInches < MIN_GATE_DISTANCE_INCHES) {
            gamepad.rumble(BLOCKED_SHOT_RUMBLE_MS)
        }
        gateBumperWasPressed = pressed
        setGate(pressed)
    }

    internal fun updateGateDistance(pose: Pose, goal: Pose = CurrAlliance.CurrGoal): Double {
        gateDistanceInches = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y())
        if (!canOpenGate) setGate(false)
        return gateDistanceInches
    }

    @JvmOverloads
    fun update(pose: Pose, velocityOffsetTPS: Double = 0.0, aimOffsetDegrees: Double = 0.0) {
        updateWithMotion(pose, 0.0, 0.0, 0.0, velocityOffsetTPS, aimOffsetDegrees)
    }

    /** Refines time of flight against predicted range, then selects the shot at impact. */
    fun updateWithMotion(
        pose: Pose,
        fieldVelocityXInchesPerSecond: Double,
        fieldVelocityYInchesPerSecond: Double,
        angularVelocityRadiansPerSecond: Double,
        velocityOffsetTPS: Double = 0.0,
        aimOffsetDegrees: Double = 0.0
    ) {
        updateFlywheelVelocity()
        val goal = CurrAlliance.CurrGoal
        val currentDistance = updateGateDistance(pose, goal)
        var flightTime = FlightTimeInterpolator.atDistance(currentDistance)
        if (sotmEnabled && flightTime.isFinite() && flightTime >= 0.0 &&
            fieldVelocityXInchesPerSecond.isFinite() && fieldVelocityYInchesPerSecond.isFinite()) {
            // Fixed-point refinement accounts for the changed range during projectile flight.
            repeat(4) {
                val futureX = ShootingPosePrediction.clampFieldCoordinate(
                    pose.x() + fieldVelocityXInchesPerSecond * flightTime)
                val futureY = ShootingPosePrediction.clampFieldCoordinate(
                    pose.y() + fieldVelocityYInchesPerSecond * flightTime)
                val futureDistance = Math.hypot(goal.x() - futureX, goal.y() - futureY)
                val refinedTime = FlightTimeInterpolator.atDistance(futureDistance)
                if (refinedTime.isFinite() && refinedTime >= 0.0) flightTime = refinedTime
            }
        }
        shotFlightTimeSeconds = flightTime
        val predictedShotPose = if (sotmEnabled) {
            ShootingPosePrediction.predict(pose,
                fieldVelocityXInchesPerSecond, fieldVelocityYInchesPerSecond,
                angularVelocityRadiansPerSecond, flightTime)
        } else pose
        // Give turret translation an extra 100 ms of lead without changing the
        // calibrated projectile flight time or flywheel distance estimate.
        val turretAimingPose = if (sotmEnabled) {
            ShootingPosePrediction.predict(pose,
                fieldVelocityXInchesPerSecond, fieldVelocityYInchesPerSecond,
                angularVelocityRadiansPerSecond,
                flightTime + TURRET_TRANSLATION_LEAD_COMPENSATION_SECONDS)
        } else pose
        this.predictedShotPose = predictedShotPose
        shooterPow = when {
            regulateAutoStop -> Flywheel.regulateAutoStop(rawShooterVelocity)
            mode == Mode.BACKUP -> Flywheel.updateBackup(predictedShotPose, shooterVelocity, velocityOffsetTPS)
            mode == Mode.AUTO -> Flywheel.updateAuto(predictedShotPose, shooterVelocity, autoFlywheel, autoHood)
            else -> Flywheel.update(predictedShotPose, shooterVelocity, velocityOffsetTPS)
        }
        when {
            mode == Mode.BACKUP -> Turret.updateToDegrees(0.0, recalibrateFromAbsolute = true)
            forceTurretZero -> Turret.updateToDegrees(0.0)
            else -> Turret.update(turretAimingPose, aimOffsetDegrees)
        }
    }

    fun targetAutoFlywheelZero() {
        autoFlywheel = 0.0
        regulateAutoStop = true
    }

    fun updateAutoFlywheelStop() {
        if (!regulateAutoStop) return
        updateFlywheelVelocity()
        shooterPow = Flywheel.regulateAutoStop(rawShooterVelocity)
    }

    private fun updateFlywheelVelocity() {
        rawShooterVelocity = shooter.velocity
        shooterVelocity = Flywheel.filterVelocity(rawShooterVelocity)
    }

    fun stop() {
        regulateAutoStop = false
        Flywheel.stop()
        shooterPow = 0.0
        stopAimingAndFeeding()
    }

    internal fun stopAimingAndFeeding() {
        Turret.stop()
        gate.position = ServoPositions.GATE_CLOSED
        gateOpen = false
        gateDistanceInches = Double.NaN
    }
}

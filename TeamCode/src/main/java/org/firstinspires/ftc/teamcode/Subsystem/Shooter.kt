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
import org.firstinspires.ftc.teamcode.control.ShotLead

object Shooter {
    enum class Mode { NORMAL, BACKUP, AUTO}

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
    @JvmOverloads
    fun updateWithMotion(
        pose: Pose,
        fieldVelocityXInchesPerSecond: Double,
        fieldVelocityYInchesPerSecond: Double,
        angularVelocityRadiansPerSecond: Double,
        velocityOffsetTPS: Double = 0.0,
        aimOffsetDegrees: Double = 0.0,
        predictedStop: Pose? = null,
        lead: ShotLead = ShotLead.FULL
    ) {
        updateFlywheelVelocity()
        val goal = CurrAlliance.CurrGoal
        val currentDistance = updateGateDistance(pose, goal)
        if (mode == Mode.BACKUP) {
            predictedShotPose = pose
            shotFlightTimeSeconds = Double.NaN
            shooterPow = if (regulateAutoStop) Flywheel.regulateAutoStop(rawShooterVelocity)
                else Flywheel.updateBackup(pose, shooterVelocity, velocityOffsetTPS)
            Turret.updateToDegrees(0.0, recalibrateFromAbsolute = true)
            return
        }
        val stop = if (sotmEnabled && predictedStop != null) {
            ShootingPosePrediction.predict(predictedStop, 0.0, 0.0)
        } else null
        val range = if (stop != null) {
            Math.hypot(goal.x() - stop.x(), goal.y() - stop.y())
        } else currentDistance
        var flightTime = FlightTimeInterpolator.atDistance(range)
        val leadVx = fieldVelocityXInchesPerSecond
        val leadVy = fieldVelocityYInchesPerSecond
        val speedSquared = leadVx * leadVx + leadVy * leadVy
        val translating = leadVx != 0.0 || leadVy != 0.0
        if (sotmEnabled && stop == null && translating && flightTime.isFinite() && flightTime >= 0.0 &&
            fieldVelocityXInchesPerSecond.isFinite() && fieldVelocityYInchesPerSecond.isFinite()) {
            // Fixed-point refinement accounts for the changed range during projectile flight.
            repeat(4) {
                val horizon = lead.seconds(flightTime, speedSquared)
                val futureX = ShootingPosePrediction.clampFieldCoordinate(
                    pose.x() + leadVx * horizon)
                val futureY = ShootingPosePrediction.clampFieldCoordinate(
                    pose.y() + leadVy * horizon)
                val futureDistance = Math.hypot(goal.x() - futureX, goal.y() - futureY)
                val refinedTime = FlightTimeInterpolator.atDistance(futureDistance)
                if (refinedTime.isFinite() && refinedTime >= 0.0) flightTime = refinedTime
            }
        }
        shotFlightTimeSeconds = flightTime
        val predictedShotPose = if (stop != null) {
            if (stop.heading() == pose.heading()) stop else Pose(stop.x(), stop.y(), pose.heading())
        } else if (sotmEnabled) {
            ShootingPosePrediction.predict(pose,
                leadVx, leadVy,
                0.0, // Chassis rotation is handled by turret velocity feedforward.
                lead.seconds(flightTime, speedSquared))
        } else pose
        this.predictedShotPose = predictedShotPose
        shooterPow = when {
            regulateAutoStop -> Flywheel.regulateAutoStop(rawShooterVelocity)
            mode == Mode.AUTO -> Flywheel.updateAuto(predictedShotPose, shooterVelocity, autoFlywheel, autoHood)
            else -> Flywheel.update(predictedShotPose, shooterVelocity, velocityOffsetTPS)
        }
        if (forceTurretZero) {
            Turret.updateToDegrees(0.0)
        } else {
            Turret.update(predictedShotPose, aimOffsetDegrees,
                if (stop != null) 0.0 else fieldVelocityXInchesPerSecond,
                if (stop != null) 0.0 else fieldVelocityYInchesPerSecond,
                angularVelocityRadiansPerSecond)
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

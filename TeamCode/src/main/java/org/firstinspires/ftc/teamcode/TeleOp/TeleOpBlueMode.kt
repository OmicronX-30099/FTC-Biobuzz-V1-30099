package org.firstinspires.ftc.teamcode.TeleOp

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.hardware.lynx.LynxModule
import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import org.firstinspires.ftc.teamcode.Subsystem.Breakbeams
import com.pedropathing.follower.Follower
import com.pedropathing.follower.ManualDrive
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.Subsystem.Flowers
import org.firstinspires.ftc.teamcode.Subsystem.Rollers
import org.firstinspires.ftc.teamcode.Subsystem.Shooter
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Flywheel
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Encoders
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Turret
import org.firstinspires.ftc.teamcode.OpModeStorage
import org.firstinspires.ftc.teamcode.Util.BlueAlliance
import org.firstinspires.ftc.teamcode.Util.CurrAlliance
import org.firstinspires.ftc.teamcode.pedro.Constants
import org.firstinspires.ftc.teamcode.control.ShootingOffsets
import org.firstinspires.ftc.teamcode.control.BrakeLead
import org.firstinspires.ftc.teamcode.control.ShotLead

@TeleOp(name = "TeleOpBlue", group = "Blue")
class TeleOpBlueMode: LinearOpMode() {
    private lateinit var follower: Follower
    private val shootingOffsets = ShootingOffsets()
    private val brakeLead = BrakeLead()
    private var peakBackupPower = 0.0
    private val poseCalibration = PoseCalibration(
        gardenPose = Pose(131.2, 134.2, 0.0),
        nearFlowerPose = Pose(83.3, 6.5, Math.toRadians(90.0))
    )
    private var lastLoopStartNanos = 0L
    private var lastTelemetryNanos = 0L
    private var crossWasPressed = false
    private var squareWasPressed = false
    private var offsetsResetWasPressed = false
    private var revolutionLeftWasPressed = false
    private var revolutionRightWasPressed = false
    private lateinit var hubs: List<LynxModule>
    private lateinit var originalCacheModes: List<LynxModule.BulkCachingMode>
    private var lastControlMs = 0.0
    private var lastTelemetryMs = 0.0
    private val loopSamples = DoubleArray(100)
    private var loopSampleIndex = 0
    private var loopSampleCount = 0
    private var loopSampleSum = 0.0
    private var shooterInitialized = false
    private var rollersInitialized = false

    private companion object {
        // Stick forward points away from the driver's wall, independent of the starting pose.
        const val DRIVER_FORWARD = Math.PI
        const val TELEMETRY_INTERVAL_MS = 200
        const val TELEMETRY_INTERVAL_NANOS = TELEMETRY_INTERVAL_MS * 1_000_000L
    }

    override fun runOpMode() {
        try {
            initializeRobot()
            telemetry.addLine("Ready: TeleOpBlue. Press START.")
            telemetry.update()
            waitForStart()
            if (isStopRequested) return
            startRobot()
            // Hardware reads provide blocking I/O; opModeIsActive yields and observes STOP.
            // Avoid the iterative OpMode's unconditional 1 ms sleep after every loop.
            while (opModeIsActive()) updateRobot()
        } finally {
            stopRobot()
        }
    }

    private fun initializeRobot() {
        telemetry.msTransmissionInterval = TELEMETRY_INTERVAL_MS
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)
        follower = Constants.createTeleOp(hardwareMap)
        resetPoseToStart()
        CurrAlliance.cur = BlueAlliance
        CurrAlliance.SwitchGoal(1)
        Breakbeams.init(hardwareMap)
        hubs = hardwareMap.getAll(LynxModule::class.java)
        originalCacheModes = hubs.map { it.bulkCachingMode }
        hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }
        hubs.forEach { it.clearBulkCache() }
        Turret.init(hardwareMap, OpModeStorage.autonomousEndTurretPosition)
        telemetry.addData("Turret angle at INIT (deg)", "%.2f", Encoders.trueDegrees)
    }

    private fun startRobot() {
        hubs.forEach { it.clearBulkCache() }
        OpModeStorage.autonomousEndPose?.let {
            follower.setPose(it)
            follower.update()
            OpModeStorage.autonomousEndPose = null
        }
        // These initializers command hardware positions, so they run only after START.
        Shooter.init(hardwareMap, initializeTurret = false)
        shooterInitialized = true
        Rollers.init(hardwareMap)
        rollersInitialized = true
        Flowers.init(hardwareMap)
        Shooter.start()
        OpModeStorage.autonomousEndTurretPosition = null
        poseCalibration.seedButtons(gamepad1)
        crossWasPressed = gamepad1.cross
        squareWasPressed = gamepad1.square
        offsetsResetWasPressed = gamepad1.triangle || gamepad2.triangle
        revolutionLeftWasPressed = gamepad2.circle
        revolutionRightWasPressed = gamepad2.square
        shootingOffsets.seedButtons(dpadLeftPressed(), dpadRightPressed(),
            dpadUpPressed(), dpadDownPressed())
        lastLoopStartNanos = 0L
        loopSampleCount = 0
        loopSampleIndex = 0
        loopSampleSum = 0.0
        lastTelemetryNanos = System.nanoTime() - TELEMETRY_INTERVAL_NANOS
    }

    private fun updateRobot() {
        val loopStartNanos = System.nanoTime()
        val previousLoopStartNanos = lastLoopStartNanos
        lastLoopStartNanos = loopStartNanos
        if (previousLoopStartNanos != 0L) {
            val sample = (loopStartNanos - previousLoopStartNanos) / 1_000_000.0
            if (loopSampleCount == loopSamples.size) loopSampleSum -= loopSamples[loopSampleIndex]
            else loopSampleCount++
            loopSamples[loopSampleIndex] = sample
            loopSampleSum += sample
            loopSampleIndex = (loopSampleIndex + 1) % loopSamples.size
        }
        // One hub snapshot serves velocity, encoder, analog and digital reads this loop.
        hubs.forEach { it.clearBulkCache() }
        if (Breakbeams.update(loopStartNanos)) {
            gamepad1.rumble(200)
            gamepad2.rumble(200)
        }

        if (poseCalibration.update(gamepad1, follower)) {
            brakeLead.reset()
            shootingOffsets.reset(dpadLeftPressed(), dpadRightPressed(),
                dpadUpPressed(), dpadDownPressed())
        }

        val crossPressed = gamepad1.cross
        if (crossPressed && !crossWasPressed) {
            Shooter.toggleMode(if (Shooter.mode == Shooter.Mode.BACKUP)
                Shooter.Mode.NORMAL else Shooter.Mode.BACKUP)
        }
        crossWasPressed = crossPressed

        val squarePressed = gamepad1.square
        if (squarePressed && !squareWasPressed) Shooter.toggleSotm()
        squareWasPressed = squarePressed
        val offsetsResetPressed = gamepad1.triangle || gamepad2.triangle
        if (offsetsResetPressed && !offsetsResetWasPressed) {
            shootingOffsets.reset(dpadLeftPressed(), dpadRightPressed(),
                dpadUpPressed(), dpadDownPressed())
        }
        offsetsResetWasPressed = offsetsResetPressed
        val revolutionLeft = gamepad2.circle
        val revolutionRight = gamepad2.square
        if (!(revolutionLeft && revolutionRight)) {
            if (revolutionLeft && !revolutionLeftWasPressed) Encoders.shiftRevolution(-1)
            if (revolutionRight && !revolutionRightWasPressed) Encoders.shiftRevolution(1)
        }
        revolutionLeftWasPressed = revolutionLeft
        revolutionRightWasPressed = revolutionRight

        val stickX = gamepad1.left_stick_x
        val stickY = gamepad1.left_stick_y
        follower.manual(ManualDrive.fieldCentric(
            -stickY.toDouble(), -stickX.toDouble(), -gamepad1.right_stick_x.toDouble(),
            follower.pose().heading() - DRIVER_FORWARD
        ))
        val driveStart = System.nanoTime()
        follower.update()
        val driveEnd = System.nanoTime()
        val pose = follower.pose()
        val fieldVelocity = follower.velocity()
        shootingOffsets.update(dpadLeftPressed(), dpadRightPressed(),
            dpadUpPressed(), dpadDownPressed())
        CurrAlliance.SelectGoalForY(pose.y())

        val intakeStart = System.nanoTime()
        Flowers.updateToggle(gamepad1.right_bumper)

        val shooterStart = System.nanoTime()
        val lead = if (Shooter.sotmEnabled && Shooter.mode == Shooter.Mode.NORMAL) {
            brakeLead.update(driveEnd, stickX, stickY, fieldVelocity.vx, fieldVelocity.vy)
        } else {
            brakeLead.reset()
            ShotLead.FULL
        }
        Shooter.updateWithMotion(pose, fieldVelocity.vx, fieldVelocity.vy, fieldVelocity.omega,
            shootingOffsets.velocityTPS, shootingOffsets.aimOffsetDegrees, lead = lead)
        Shooter.updateGateFromGamepad(gamepad1)
        peakBackupPower = if (Shooter.mode == Shooter.Mode.BACKUP)
            maxOf(peakBackupPower, kotlin.math.abs(Turret.motorPower)) else 0.0
        Rollers.update(gamepad1, Shooter.gateOpen)
        val controlEnd = System.nanoTime()
        lastControlMs = (controlEnd - loopStartNanos) / 1_000_000.0

        // Status runs at 5 Hz; drive, localization and feedback remain at full loop rate.
        if (previousLoopStartNanos != 0L &&
            loopStartNanos - lastTelemetryNanos >= TELEMETRY_INTERVAL_NANOS) {
            val telemetryStart = System.nanoTime()
            val loopTimeMs = (loopStartNanos - previousLoopStartNanos) / 1_000_000.0
            telemetry.addData("Robot position (in)", "x: %.2f, y: %.2f", pose.x(), pose.y())
            telemetry.addData("Robot heading (deg)", "%.1f", Math.toDegrees(pose.heading()))
            telemetry.addData("Target goal", "%d (%.1f, %.1f)",
                if (CurrAlliance.useGoal1) 1 else 2, Flywheel.goalTargetX, Flywheel.goalTargetY)
            telemetry.addData("Shooting mode (gamepad 1 Cross)", Shooter.mode)
            telemetry.addData("SOTM (gamepad 1 Square)", "%s", when {
                !Shooter.sotmEnabled -> "OFF"
                Shooter.mode != Shooter.Mode.NORMAL -> "Inactive"
                lead == ShotLead.FULL -> "Push | full SOTM"
                else -> "Lambert"
            })
            telemetry.addData("Target flywheel velocity (ticks/s)", "%.1f", Flywheel.flyWheelVelo)
            telemetry.addData("Current flywheel velocity (ticks/s)", "%.1f", Shooter.shooterVelocity)
            telemetry.addData("Flywheel raw velocity (ticks/s)", "%.1f", Shooter.rawShooterVelocity)
            telemetry.addData("Hood position", "%.3f", Flywheel.hoodPosition)
            telemetry.addData("Gate distance (in)", "%.2f / %s", Shooter.gateDistanceInches,
                if (Shooter.canOpenGate) "eligible" else "blocked")
            telemetry.addData("Flywheel distance (in)", "%.2f", Flywheel.distanceToGoalInches)
            if (Rollers.intakeCurrentLimitTripped) {
                telemetry.addLine("Intake current limit tripped. Stop forward intake to reset.")
            }
            if (Shooter.mode == Shooter.Mode.NORMAL && Flywheel.AUTO_DISTANCE_SHOT) {
                telemetry.addData("Calibrated / commanded TPS", "%.1f / %.1f",
                    Flywheel.calibratedVelocityTPS, Flywheel.flyWheelVelo)
                telemetry.addData("Hood calibration endpoint held", Flywheel.shotClamped)
            }
            telemetry.addData("Turret angle / target (deg)", "%.2f / %.2f", Encoders.trueDegrees, Turret.targetDegrees)
            telemetry.addData("Turret speed / target (deg/s)", "%.1f / %.1f",
                Encoders.velocityDegreesPerSecond, Turret.targetRateDegPerSec)
            if (Shooter.mode == Shooter.Mode.BACKUP) {
                telemetry.addData("Encoder relative / absolute at check (deg)", "%.2f / %.2f",
                    Encoders.relativeDegreesAtCalibration, Encoders.absoluteDegreesAtCalibration)
                telemetry.addData("Encoder drift / largest (deg), correction accepted", "%.2f / %.2f / %s",
                    Encoders.calibrationErrorDegrees, Encoders.largestCalibrationErrorDegrees,
                    Encoders.calibrationAccepted)
                telemetry.addData("Backup peak power since display", "%.3f", peakBackupPower)
                peakBackupPower = 0.0
            }
            telemetry.addData("Aim offset (deg)", "%.1f", shootingOffsets.aimOffsetDegrees)
            telemetry.addData("Shooter trim (ticks/s)", "%.0f", shootingOffsets.velocityTPS)
            // Start-to-start timing includes the previous loop's telemetry and SDK overhead.
            telemetry.addData("Loop time (ms)", "%.2f", loopTimeMs)
            var maximum = 0.0
            for (i in 0 until loopSampleCount) {
                maximum = maxOf(maximum, loopSamples[i])
            }
            telemetry.addData("Loop avg / max (last 100, ms)", "%.2f / %.2f",
                loopSampleSum / loopSampleCount, maximum)
            telemetry.addData("Control / drive / shooter (ms)", "%.2f / %.2f / %.2f",
                lastControlMs, (driveEnd - driveStart) / 1_000_000.0,
                (controlEnd - shooterStart) / 1_000_000.0)
            telemetry.addData("Inputs / intake+servos (ms)", "%.2f / %.2f",
                (driveStart - loopStartNanos) / 1_000_000.0,
                (shooterStart - intakeStart) / 1_000_000.0)
            telemetry.addData("Previous telemetry (ms)", "%.2f", lastTelemetryMs)
            telemetry.update()
            lastTelemetryMs = (System.nanoTime() - telemetryStart) / 1_000_000.0
            lastTelemetryNanos = loopStartNanos
        }
    }

    private fun resetPoseToStart() {
        shootingOffsets.reset(dpadLeftPressed(), dpadRightPressed(),
            dpadUpPressed(), dpadDownPressed())
        // Rotate the Red reset pose 180 degrees around the field center (70.75, 70.75).
        follower.setPose(Pose(133.3, 134.2, Math.toRadians(270.0)))
    }

    private fun dpadLeftPressed() = gamepad1.dpad_left || gamepad2.dpad_left
    private fun dpadRightPressed() = gamepad1.dpad_right || gamepad2.dpad_right
    private fun dpadUpPressed() = gamepad1.dpad_up || gamepad2.dpad_up
    private fun dpadDownPressed() = gamepad1.dpad_down || gamepad2.dpad_down

    private fun stopRobot() {
        try {
            if (shooterInitialized) Shooter.stop()
        } finally {
            try {
                if (rollersInitialized) Rollers.stop()
            } finally {
                try {
                    if (::follower.isInitialized) {
                        follower.manual(0.0, 0.0, 0.0)
                        follower.update()
                    }
                } finally {
                    if (::hubs.isInitialized && ::originalCacheModes.isInitialized) {
                        hubs.forEachIndexed { i, hub -> hub.bulkCachingMode = originalCacheModes[i] }
                    }
                }
            }
        }
    }
}

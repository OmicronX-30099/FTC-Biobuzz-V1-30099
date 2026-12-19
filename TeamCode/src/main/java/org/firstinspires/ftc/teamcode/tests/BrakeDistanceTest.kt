package org.firstinspires.ftc.teamcode.tests

import com.pedropathing.math.Pose
import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.control.BrakeCalibration
import org.firstinspires.ftc.teamcode.control.BrakePrediction
import org.firstinspires.ftc.teamcode.control.BrakeSamples
import org.firstinspires.ftc.teamcode.pedro.Constants
import kotlin.math.*

/** Freeze the signed robot axis at release for both speed and stopping distance. */
internal class BrakeAxis(val x: Double, val y: Double, val forward: Boolean) {
    fun project(dx: Double, dy: Double) = dx*x + dy*y

    companion object {
        fun fromVelocity(heading: Double, vx: Double, vy: Double): BrakeAxis? {
            val c = cos(heading)
            val s = sin(heading)
            val longitudinal = vx*c + vy*s
            val lateral = vy*c - vx*s
            val forward = abs(longitudinal) >= abs(lateral)
            val component = if (forward) longitudinal else lateral
            if (abs(component) < hypot(vx, vy) * cos(Math.toRadians(25.0))) return null
            val direction = sign(component)
            return if (forward) BrakeAxis(direction*c, direction*s, true)
            else BrakeAxis(-direction*s, direction*c, false)
        }
    }
}

/** Median rejects isolated encoder dips. Only a sustained rebound invalidates a stop. */
internal class BrakeRebound {
    private var older = 0.0
    private var last = 0.0
    private var minimum = 0.0
    private var risingSince = -1L

    fun reset(speed: Double) {
        older = speed
        last = speed
        minimum = speed
        risingSince = -1L
    }

    fun sustained(now: Long, speed: Double): Boolean {
        val median = speed.coerceIn(min(older, last), max(older, last))
        older = last
        last = speed
        minimum = min(minimum, median)
        if (median - minimum <= max(3.0, minimum * 0.10)) {
            risingSince = -1L
            return false
        }
        if (risingSince < 0) risingSince = now
        return now - risingSince >= 60_000_000L
    }
}

@TeleOp(name = "BRAKE Distance Test", group = "Tests")
class BrakeDistanceTest : LinearOpMode() {
    private var forward = BrakeSamples()
    private var strafe = BrakeSamples()
    private var recording: BrakeSamples? = null
    private var status = "Drive straight or strafe, then release"
    private var wasDriving = false
    private var releaseTime = 0L
    private var restTime = 0L
    private var startX = 0.0
    private var startY = 0.0
    private var startHeading = 0.0
    private var dirX = 0.0
    private var dirY = 0.0
    private var initialSpeed = 0.0
    private val rebound = BrakeRebound()
    private lateinit var calibration: BrakeCalibration
    private var saveStatus = ""

    private fun reject(reason: String) {
        recording = null
        status = "Skipped: $reason"
    }

    private fun sample(now: Long, driving: Boolean, pose: Pose, vx: Double, vy: Double, omega: Double) {
        val release = wasDriving && !driving
        wasDriving = driving
        if (driving) {
            if (recording != null) reject("stick moved before rest")
            return
        }
        if (!release && recording == null) return
        val speed = hypot(vx, vy)
        if (!speed.isFinite() || !omega.isFinite() || !pose.heading().isFinite() ||
            !pose.x().isFinite() || !pose.y().isFinite()) return reject("invalid localization")
        if (release) {
            startHeading = pose.heading()
            val axis = BrakeAxis.fromVelocity(startHeading, vx, vy)
                ?: return reject("more than 25 deg off axis")
            initialSpeed = axis.project(vx, vy)
            if (initialSpeed !in 8.0..100.0) return reject("axis speed %.1f in/s, need 8–100".format(initialSpeed))
            dirX = axis.x
            dirY = axis.y
            recording = if (axis.forward) forward else strafe
            startX = pose.x()
            startY = pose.y()
            rebound.reset(initialSpeed)
            releaseTime = now
            restTime = 0
            status = "Measuring. Keep sticks centered"
        }
        val samples = recording ?: return
        // Check actual heading excursion instead of rejecting a single noisy yaw-rate sample.
        val turn = abs(Math.IEEEremainder(pose.heading() - startHeading, 2 * PI))
        if (turn > Math.toRadians(10.0)) return reject("turned %.1f deg during stop".format(Math.toDegrees(turn)))
        if (now - releaseTime > 2_000_000_000L) return reject("stop took over 2 s")
        if (rebound.sustained(now, abs(vx*dirX + vy*dirY))) return reject("sustained axis speed increase")
        if (speed > 1.5) {
            restTime = 0
            return
        }
        if (restTime == 0L) restTime = now
        if (now - restTime < 120_000_000L) return
        val dx = pose.x() - startX
        val dy = pose.y() - startY
        val distance = dx*dirX + dy*dirY
        val drift = abs(dx*dirY - dy*dirX)
        if (distance !in 0.01..60.0) return reject("axis travel %.2f in".format(distance))
        if (drift > max(1.5, 0.5 * distance)) return reject("drift %.1f in over %.1f in".format(drift, distance))
        samples.add(initialSpeed, distance)
        saveStatus = if (calibration.saveProgress(forward, strafe)) "Auto-saved for TeleOp"
            else "Progress saved | waiting for valid fits"
        recording = null
        status = "%s %.1f in/s -> %.2f in, %.0f ms | drift %.1f in".format(
            if (samples === forward) "Forward" else "Strafe", initialSpeed, distance, (restTime-releaseTime)/1e6, drift)
    }

    private fun report(label: String, samples: BrakeSamples) {
        val fit = samples.curve
        when {
            fit != null -> telemetry.addData(label, "%d | %.5f v + %.6f v² | max %.1f | MAE %.2f in",
                samples.count, fit.linear, fit.quadratic, fit.maxSpeed, samples.error)
            samples.error.isFinite() -> telemetry.addData(label, "Check fit | MAE %.2f in", samples.error)
            else -> telemetry.addData(label, "%d stops | need 5+, span 15+ in/s", samples.count)
        }
    }

    override fun runOpMode() {
        calibration = BrakeCalibration(hardwareMap.appContext)
        forward = calibration.loadForward()
        strafe = calibration.loadStrafe()
        saveStatus = "Restored ${forward.count} forward, ${strafe.count} strafe"
        telemetry.addLine(saveStatus)
        val follower = Constants.create(hardwareMap)
        val hubs = hardwareMap.getAll(LynxModule::class.java)
        val modes = hubs.map { it.bulkCachingMode }
        val presets = floatArrayOf(0.2f, 0.4f, 0.6f, 0.8f)
        var preset = 0
        telemetry.addLine("Cross cycles power at rest. Hold one D-pad direction, release to measure.")
        telemetry.addLine("Manual drive. Collect 5+ stops per axis at varied speeds.")
        telemetry.addData("Saved calibration", calibration.load() != null)
        telemetry.update()
        waitForStart()
        if (isStopRequested) return
        var lastDisplay = 0L
        var previous = 0L
        var triangle = gamepad1.triangle
        var square = gamepad1.square
        var clear = gamepad1.circle
        var cross = gamepad1.cross
        var dpadReady = false
        try {
            hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }
            while (opModeIsActive()) {
                hubs.forEach { it.clearBulkCache() }
                val up = gamepad1.dpad_up
                val down = gamepad1.dpad_down
                val left = gamepad1.dpad_left
                val right = gamepad1.dpad_right
                val held = up || down || left || right
                val horizontal = left || right
                val vertical = up || down
                // Require release after START or an ambiguous direction.
                if (!held) dpadReady = true
                else if ((horizontal && vertical) || (up && down) || (left && right)) {
                    dpadReady = false
                    wasDriving = false
                    reject("release D-pad, then hold one direction")
                }
                val power = presets[preset]
                val x = when {
                    !held -> gamepad1.left_stick_x
                    !dpadReady -> 0f
                    left -> -power
                    right -> power
                    else -> 0f
                }
                val y = when {
                    !held -> gamepad1.left_stick_y
                    !dpadReady -> 0f
                    up -> -power
                    down -> power
                    else -> 0f
                }
                val turn = if (held) 0.0 else -gamepad1.right_stick_x.toDouble()
                follower.manual(-y.toDouble(), -x.toDouble(), turn)
                follower.update()
                val now = System.nanoTime()
                val velocity = follower.velocity()
                val driving = BrakePrediction.driving(x, y)
                if (now - previous > 100_000_000L && (recording != null || wasDriving)) {
                    reject("loop gap")
                    wasDriving = false
                }
                previous = now
                sample(now, driving, follower.pose(), velocity.vx, velocity.vy, velocity.omega)
                val erase = gamepad1.circle && gamepad1.left_bumper
                val speed = hypot(velocity.vx, velocity.vy)
                if (!held && !driving && recording == null && speed < 1.5) {
                    when {
                        gamepad1.cross && !cross -> preset = (preset + 1) % presets.size
                        erase && !clear -> {
                            calibration.clear()
                            saveStatus = "Disabled until next valid save"
                        }
                        gamepad1.square && !square -> {
                            forward = BrakeSamples()
                            strafe = BrakeSamples()
                            calibration.saveProgress(forward, strafe)
                            saveStatus = "Samples reset"
                        }
                        gamepad1.triangle && !triangle -> {
                            saveStatus = if (calibration.saveProgress(forward, strafe))
                                "Saved for next TeleOp INIT" else "Progress saved | waiting for valid fits"
                        }
                    }
                }
                cross = gamepad1.cross
                triangle = gamepad1.triangle
                square = gamepad1.square
                clear = erase
                if (now - lastDisplay >= 200_000_000L) {
                    telemetry.addData("D-pad power", "%.0f%% | Cross cycles at rest", presets[preset] * 100)
                    telemetry.addData("Speed (in/s)", "%.1f", speed)
                    telemetry.addLine(status)
                    telemetry.addLine(saveStatus)
                    report("Forward", forward)
                    report("Strafe", strafe)
                    telemetry.addLine("At rest: Triangle save | Square reset samples | L1 + Circle clear saved")
                    telemetry.update()
                    lastDisplay = now
                }
            }
        } finally {
            try {
                follower.manual(0.0, 0.0, 0.0)
                follower.update()
            } finally {
                hubs.forEachIndexed { i, hub -> hub.bulkCachingMode = modes[i] }
            }
        }
    }
}

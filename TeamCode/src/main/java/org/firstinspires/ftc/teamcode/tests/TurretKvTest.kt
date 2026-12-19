package org.firstinspires.ftc.teamcode.tests

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Encoders
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Turret
import org.firstinspires.ftc.teamcode.Subsystem.Turret.TurretConfig
import kotlin.math.abs

@TeleOp(name = "Turret kV Test", group = "Tests")
class TurretKvTest : LinearOpMode() {
    private data class Sample(val speed: Double, val power12: Double)
    private data class Fit(val kV: Double, val friction: Double, val rSquared: Double)

    private fun fit(points: List<Sample>): Fit? {
        if (points.size < 4) return null
        val speed = points.map { it.speed }.average()
        val power = points.map { it.power12 }.average()
        val xx = points.sumOf { (it.speed - speed) * (it.speed - speed) }
        val yy = points.sumOf { (it.power12 - power) * (it.power12 - power) }
        val xy = points.sumOf { (it.speed - speed) * (it.power12 - power) }
        if (xx <= 0 || yy <= 0 || xy <= 0) return null
        return Fit(xy / xx, power - speed * xy / xx, xy * xy / (xx * yy))
    }

    private fun checkRun() {
        check(opModeIsActive() && gamepad1.cross && !gamepad1.circle) { "Stopped by driver" }
        Encoders.update()
        val angle = Encoders.trueDegrees
        check(abs(angle) < 120 && angle > TurretConfig.MIN_ANGLE_DEG + 30 &&
            angle < TurretConfig.MAX_ANGLE_DEG - 30) { "Travel limit" }
    }

    private fun measure(power: Double, battery: VoltageSensor): Sample? {
        checkRun()
        check(abs(power) <= TurretConfig.MAX_POWER) { "Above configured power limit" }
        val startAngle = Encoders.trueDegrees
        val direction = kotlin.math.sign(power)
        val angles = DoubleArray(3)
        val times = DoubleArray(3)
        val volts = DoubleArray(3)
        try {
            Turret.turret.power = power
            val start = System.nanoTime()
            var previous = 0.0
            // Discard startup, then compare two consecutive speed windows.
            for (i in angles.indices) {
                do {
                    checkRun()
                    val elapsed = (System.nanoTime() - start) / 1e9
                    check(elapsed - previous < 0.08) { "Loop delay" }
                    previous = elapsed
                    val travel = direction * (Encoders.trueDegrees - startAngle)
                    check(travel >= -1 && (elapsed < 0.18 || travel > 1)) {
                        "Check encoder direction or stalled motor"
                    }
                } while (previous < 0.35 + i * 0.14)
                times[i] = previous
                angles[i] = Encoders.trueDegrees
                volts[i] = battery.voltage
                check(volts[i].isFinite() && volts[i] > 0) { "Invalid battery voltage" }
            }
        } finally {
            Turret.turret.power = 0.0
        }
        val first = direction * (angles[1] - angles[0]) / (times[1] - times[0])
        val second = direction * (angles[2] - angles[1]) / (times[2] - times[1])
        val speed = direction * (angles[2] - angles[0]) / (times[2] - times[0])
        val reason = when {
            speed < 10 -> "too slow"
            abs(first - second) > 0.15 * speed -> "speed changed >15%"
            else -> null
        }
        telemetry.addData("Last sweep", "%+.2f | %.1f / %.1f deg/s | %s",
            power, first, second, reason ?: "accepted")
        if (reason != null) return null
        return Sample(speed, abs(power) * volts.average() / 12)
    }

    // Give each power level equal weight. A third pass can resolve a noisy pair.
    private fun representative(samples: List<Sample>): Sample? {
        val sorted = samples.sortedBy { it.speed }
        val pair = sorted.zipWithNext().minByOrNull { (a, b) -> b.speed - a.speed } ?: return null
        val (low, high) = pair
        val speed = (low.speed + high.speed) / 2
        if (high.speed - low.speed > 0.15 * speed) return null
        return Sample(speed, (low.power12 + high.power12) / 2)
    }

    override fun runOpMode() {
        val battery = hardwareMap.voltageSensor.firstOrNull() ?: error("Voltage sensor required")
        Turret.init(hardwareMap)
        telemetry.addLine("Physically center turret before INIT. Keep sweep clear.")
        telemetry.addData("Initial angle (deg)", Encoders.trueDegrees)
        telemetry.msTransmissionInterval = 100
        telemetry.addLine("Hold Cross for 24–36 sweeps. Release Cross or press Circle to abort.")
        telemetry.update()
        waitForStart()
        if (isStopRequested) return
        Turret.start()
        val positive = mutableListOf<Sample>()
        val negative = mutableListOf<Sample>()
        try {
            while (opModeIsActive() && !gamepad1.cross && !gamepad1.circle) idle()
            checkRun()
            check(abs(Encoders.trueDegrees) <= 10) { "Center turret and restart" }
            val summary = mutableListOf<String>()
            for (level in listOf(0.12, 0.15, 0.18, 0.21, 0.24, 0.27)) {
                val plus = mutableListOf<Sample>()
                val minus = mutableListOf<Sample>()
                for (trial in 1..3) {
                    // Retry in pairs to avoid accumulating travel in one direction.
                    checkRun()
                    val first = if (Encoders.trueDegrees > 0) -level else level
                    for (power in listOf(first, -first)) {
                        telemetry.addData("Hold Cross", "Power %+.2f | pair %d/3", power, trial)
                        telemetry.update()
                        val point = measure(power, battery)
                        if (point != null) {
                            if (power > 0) plus.add(point) else minus.add(point)
                        }
                        repeat(30) {
                            checkRun()
                            sleep(10)
                        }
                    }
                    if (representative(plus) != null && representative(minus) != null) break
                }
                val forwardPoint = representative(plus)
                val reversePoint = representative(minus)
                if (forwardPoint != null && reversePoint != null) {
                    positive.add(forwardPoint)
                    negative.add(reversePoint)
                }
                fun describe(point: Sample?, count: Int) = when {
                    point != null -> "%.1f".format(point.speed)
                    count < 2 -> "$count steady"
                    else -> "spread >15%"
                }
                summary.add("%.2f | + %s / - %s".format(level,
                    describe(forwardPoint, plus.size), describe(reversePoint, minus.size)))
            }
            val forward = fit(positive)
            val reverse = fit(negative)
            telemetry.addLine("Done. Release Cross. Matched levels: ${positive.size}/6 (need 4)")
            for ((label, result) in listOf("+" to forward, "-" to reverse)) {
                if (result == null) telemetry.addLine("$label insufficient matched levels or invalid slope")
                else telemetry.addData(label, "kV %.6f | friction %.3f | R² %.3f",
                    result.kV, result.friction, result.rSquared)
            }
            if (forward != null && reverse != null) {
                val mean = (forward.kV + reverse.kV) / 2
                val difference = abs(forward.kV - reverse.kV) / mean
                if (minOf(forward.rSquared, reverse.rSquared) >= 0.97 && difference <= 0.15) {
                    telemetry.addData("Estimated kV (12V power per deg/s)", "%.7f", mean)
                } else {
                    if (forward.rSquared < 0.97) telemetry.addLine("+ R² below 0.97")
                    if (reverse.rSquared < 0.97) telemetry.addLine("- R² below 0.97")
                    if (difference > 0.15) telemetry.addLine("Directional kV difference above 15%")
                }
            }
            summary.forEach { telemetry.addLine(it) }
        } catch (failure: IllegalStateException) {
            telemetry.addData("Aborted", failure.message)
        } finally {
            Turret.stop()
        }
        telemetry.msTransmissionInterval = 0
        telemetry.update()
        while (opModeIsActive()) idle()
    }
}

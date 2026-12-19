package org.firstinspires.ftc.teamcode.control

import com.pedropathing.math.Pose
import kotlin.math.*

data class BrakeCurve(val linear: Double, val quadratic: Double, val maxSpeed: Double) {
    fun distance(speed: Double) = speed * (linear + quadratic * speed)
    fun valid() = linear.isFinite() && quadratic.isFinite() && linear >= 0 && quadratic >= 0 &&
        maxSpeed in 20.0..100.0 && distance(maxSpeed) in 0.1..60.0
}

/** Updated only when a calibration stop finishes. Fit distance = a*v + b*v² through zero. */
class BrakeSamples {
    fun encode() = speeds.indices.joinToString(";") { "${speeds[it]},${distances[it]}" }

    companion object {
        fun decode(data: String): BrakeSamples {
            val samples = BrakeSamples()
            for (row in data.split(';')) {
                val speed = row.substringBefore(',').toDoubleOrNull() ?: continue
                val distance = row.substringAfter(',', "").toDoubleOrNull() ?: continue
                if (speed in 8.0..100.0 && distance in 0.01..60.0) {
                    samples.speeds.add(speed)
                    samples.distances.add(distance)
                }
            }
            if (samples.count > 0) samples.fit()
            return samples
        }
    }
    private val speeds = mutableListOf<Double>()
    private val distances = mutableListOf<Double>()
    val count get() = speeds.size
    var error = Double.NaN
        private set
    var curve: BrakeCurve? = null
        private set

    fun add(speed: Double, distance: Double) {
        speeds.add(speed)
        distances.add(distance)
        fit()
    }

    private fun fit() {
        val maxSpeed = speeds.maxOrNull()!!
        if (count < 5 || maxSpeed - speeds.minOrNull()!! < 15) return
        var v2 = 0.0
        var v3 = 0.0
        var v4 = 0.0
        var vd = 0.0
        var v2d = 0.0
        for (i in speeds.indices) {
            val v = speeds[i]
            v2 += v*v
            v3 += v*v*v
            v4 += v*v*v*v
            vd += v*distances[i]
            v2d += v*v*distances[i]
        }
        val det = v2*v4 - v3*v3
        // Refit on the boundary if either unconstrained coefficient is negative.
        val fit = when {
            vd*v4 <= v2d*v3 -> BrakeCurve(0.0, v2d/v4, maxSpeed)
            v2d*v2 <= vd*v3 -> BrakeCurve(vd/v2, 0.0, maxSpeed)
            else -> BrakeCurve((vd*v4 - v2d*v3)/det, (v2d*v2 - vd*v3)/det, maxSpeed)
        }
        error = speeds.indices.sumOf { abs(fit.distance(speeds[it]) - distances[it]) } / count
        curve = fit.takeIf { it.valid() && error <= 1.0 }
    }
}

class BrakePrediction(val forward: BrakeCurve, val strafe: BrakeCurve) {
    companion object {
        fun driving(x: Float, y: Float) = x*x + y*y > 0.08f * 0.08f
    }

    private var armed = false
    private var destination: Pose? = null
    private var previousTime = 0L
    private var progressTime = 0L
    private var releaseSpeed = 0.0
    private var progressSpeed = 0.0
    private var directionX = 0.0
    private var directionY = 0.0
    fun reset() {
        armed = false
        destination = null
    }

    // Freeze the estimated stop in field coordinates. Only allocate a pose on release.
    fun update(now: Long, driving: Boolean, pose: Pose, vx: Double, vy: Double, omega: Double): Pose? {
        val gap = now - previousTime
        previousTime = now
        if (driving) {
            armed = true
            destination = null
            return null
        }
        val released = armed
        armed = false
        if (!released && destination == null) return null
        val speed = sqrt(vx*vx + vy*vy)
        if (gap !in 1L..100_000_000L || !speed.isFinite() || speed < 2 ||
            !omega.isFinite() || abs(omega) > 0.35 || !pose.heading().isFinite()) {
            destination = null
            return null
        }
        if (released) {
            if (speed < 8) return null
            directionX = vx / speed
            directionY = vy / speed
            val along = directionX*cos(pose.heading()) + directionY*sin(pose.heading())
            // Interpolate diagonal stops between the two measured robot axes.
            val weight = along*along
            val maxSpeed = weight*forward.maxSpeed + (1-weight)*strafe.maxSpeed
            if (speed > maxSpeed) return null
            val distance = weight*forward.distance(speed) + (1-weight)*strafe.distance(speed)
            destination = Pose(pose.x() + directionX*distance, pose.y() + directionY*distance, pose.heading())
            releaseSpeed = speed
            progressSpeed = speed
            progressTime = now
            return null
        }
        val stop = destination ?: return null
        val remaining = (stop.x()-pose.x())*directionX + (stop.y()-pose.y())*directionY
        if (speed > progressSpeed + 2 || now - progressTime > 100_000_000L ||
            vx*directionX + vy*directionY < 0.94*speed || remaining < -1) {
            destination = null
            return null
        }
        if (speed <= progressSpeed - 1) {
            progressSpeed = speed
            progressTime = now
        }
        if (progressSpeed > releaseSpeed - 2) return null
        return stop
    }
}

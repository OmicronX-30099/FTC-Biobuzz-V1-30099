package org.firstinspires.ftc.teamcode.control

import kotlin.math.abs
import kotlin.math.sqrt

enum class ShotLead {
    LAMBERT, FULL;

    // RevAmped-Decode-V2 (3dbc4cb), LambertApproximator.compute() at 0.5 s:
    // a=0.001503, b=0.1239, reference speed=72 in/s. Both outputs scale with speed.
    private companion object {
        const val DISPLACEMENT_SECONDS = 0.214980158603
        const val REMAINING_SPEED_RATIO = 0.0889184073
    }

    fun seconds(flightTime: Double, speedSquared: Double): Double {
        if (this == FULL) return flightTime
        // Their solver skips airborne drift when predicted speed is below 1 in/s.
        if (speedSquared * REMAINING_SPEED_RATIO * REMAINING_SPEED_RATIO < 1.0) {
            return DISPLACEMENT_SECONDS
        }
        return DISPLACEMENT_SECONDS + REMAINING_SPEED_RATIO * flightTime
    }
}

/** Distinguish neutral-stick coasting from an apparent external push. */
class BrakeLead {
    private var lastTime = 0L
    private var driving = false
    private var pushed = false
    private var baselineSpeed = 0.0
    private var baselineTime = 0L
    private var directionX = 0.0
    private var directionY = 0.0

    fun reset() {
        driving = false
        pushed = false
        baselineSpeed = 0.0
        lastTime = 0L
    }

    fun update(now: Long, stickX: Float, stickY: Float, vx: Double, vy: Double): ShotLead {
        if (now - lastTime !in 1L..100_000_000L) reset()
        lastTime = now
        if (abs(stickX) > 0.1f || abs(stickY) > 0.1f) {
            driving = true
            pushed = false
            return ShotLead.LAMBERT
        }

        val speed = sqrt(vx * vx + vy * vy)
        if (!speed.isFinite() || speed < 2.0) {
            reset()
            return ShotLead.LAMBERT
        }
        if (driving) {
            driving = false
            directionX = vx / speed
            directionY = vy / speed
            baselineSpeed = speed
            baselineTime = now
        }
        // Latch through the push until the driver takes over or speed drops below 2 in/s.
        if (!pushed && speed >= 4.0) {
            val fromRest = baselineSpeed == 0.0
            val deflected = vx * directionX + vy * directionY < 0.94 * speed
            val accelerating = speed >= baselineSpeed + 3.0
            val sustained = now - baselineTime >= 120_000_000L && speed > baselineSpeed - 1.0
            pushed = fromRest || deflected || accelerating || sustained
        }
        if (speed <= baselineSpeed - 1.0) {
            baselineSpeed = speed
            baselineTime = now
        }
        return if (pushed) ShotLead.FULL else ShotLead.LAMBERT
    }
}

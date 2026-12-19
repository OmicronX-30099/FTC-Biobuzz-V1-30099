package org.firstinspires.ftc.teamcode.control

import org.junit.Assert.assertEquals
import org.junit.Test

class BrakeLeadTest {
    private val detector = BrakeLead()
    private var now = 1_000_000_000L

    private fun step(vx: Double, vy: Double = 0.0, driving: Boolean = false): ShotLead {
        now += 20_000_000L
        return detector.update(now, 0f, if (driving) -0.6f else 0f, vx, vy)
    }

    @Test fun matchesReferenceDisplacementAndRemainingVelocity() {
        assertEquals(11.444595, 40 * ShotLead.LAMBERT.seconds(0.8, 1600.0), 1e-5)
        assertEquals(2.149802, 10 * ShotLead.LAMBERT.seconds(0.8, 100.0), 1e-5)
        assertEquals(32.0, 40 * ShotLead.FULL.seconds(0.8, 1600.0), 1e-9)
    }

    @Test fun continuousWhileDrivingAndSlowingDown() {
        repeat(20) { assertEquals(ShotLead.LAMBERT, step(40.0, driving = true)) }
        for (speed in 40 downTo 0) assertEquals(ShotLead.LAMBERT, step(speed.toDouble()))
    }

    @Test fun pushFromRestLatchesUntilSettledOrDriving() {
        step(0.0)
        assertEquals(ShotLead.LAMBERT, step(0.0, 2.5))
        assertEquals(ShotLead.FULL, step(0.0, 10.0))
        assertEquals(ShotLead.FULL, step(0.0, 3.0))
        assertEquals(ShotLead.LAMBERT, step(0.0))
        assertEquals(ShotLead.FULL, step(-12.0))
        assertEquals(ShotLead.LAMBERT, step(-12.0, driving = true))
    }

    @Test fun detectsReaccelerationDeflectionAndSustainedMotion() {
        fun coast() {
            step(35.0, driving = true)
            step(30.0)
            assertEquals(ShotLead.LAMBERT, step(20.0))
        }
        coast()
        assertEquals(ShotLead.FULL, step(24.0))
        coast()
        assertEquals(ShotLead.FULL, step(0.0, 15.0))
        coast()
        repeat(5) { assertEquals(ShotLead.LAMBERT, step(20.0)) }
        assertEquals(ShotLead.FULL, step(20.0))
        assertEquals(ShotLead.LAMBERT, step(Double.NaN))
    }
}

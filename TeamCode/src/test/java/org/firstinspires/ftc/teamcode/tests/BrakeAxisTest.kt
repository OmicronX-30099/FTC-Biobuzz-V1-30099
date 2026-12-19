package org.firstinspires.ftc.teamcode.tests

import org.junit.Assert.*
import org.junit.Test
import org.firstinspires.ftc.teamcode.control.BrakeSamples

class BrakeAxisTest {
    @Test fun ignoresBriefSpikesButRejectsSustainedAcceleration() {
        val check = BrakeRebound()
        check.reset(48.0)
        val speeds = listOf(38, 46, 45, 51, 40, 30, 18, 10, 3, 0)
        speeds.forEachIndexed { i, speed ->
            assertFalse(check.sustained(i * 20_000_000L, speed.toDouble()))
        }
        check.reset(40.0)
        repeat(3) { assertFalse(check.sustained(it * 20_000_000L, 20.0)) }
        repeat(4) { assertFalse(check.sustained((it + 3) * 20_000_000L, 30.0)) }
        assertTrue(check.sustained(140_000_000L, 30.0))
    }

    @Test fun partialProgressResumesAndRestoresFit() {
        val samples = BrakeSamples()
        for (i in 1..4) samples.add(i * 10.0, i.toDouble())
        val resumed = BrakeSamples.decode(samples.encode())
        assertEquals(4, resumed.count)
        assertNull(resumed.curve)
        resumed.add(50.0, 5.0)
        assertNotNull(resumed.curve)
        assertEquals(resumed.curve, BrakeSamples.decode(resumed.encode()).curve)
        assertEquals(0, BrakeSamples.decode("").count)
    }

    @Test fun driftIsExcludedFromBothMeasurements() {
        val reverse = BrakeAxis.fromVelocity(Math.PI / 2, 10.0, -30.0)!!
        assertTrue(reverse.forward)
        assertEquals(30.0, reverse.project(10.0, -30.0), 1e-8)
        assertEquals(6.0, reverse.project(2.0, -6.0), 1e-8)
        val right = BrakeAxis.fromVelocity(0.0, 8.0, -20.0)!!
        assertFalse(right.forward)
        assertEquals(20.0, right.project(8.0, -20.0), 1e-8)
        assertNull(BrakeAxis.fromVelocity(0.0, 20.0, 20.0))
    }
}

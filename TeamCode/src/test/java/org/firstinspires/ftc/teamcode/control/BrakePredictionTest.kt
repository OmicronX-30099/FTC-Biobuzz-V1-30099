package org.firstinspires.ftc.teamcode.control

import com.pedropathing.math.Pose
import org.junit.Assert.*
import org.junit.Test

class BrakePredictionTest {
    private val model = BrakePrediction(BrakeCurve(0.1, 0.001, 50.0), BrakeCurve(0.05, 0.002, 45.0))
    private var now = 0L
    private fun step(speed: Double, driving: Boolean = false, heading: Double = 0.0,
                     x: Double = 10.0, gap: Long = 20): Pose? {
        now += gap * 1_000_000
        return model.update(now, driving, Pose(x, 10.0, heading), speed, 0.0, 0.0)
    }

    @Test fun fitNeedsSpreadAndRecoversKnownCoefficients() {
        val data = BrakeSamples()
        repeat(5) { data.add(10.0, 1.1) }
        assertNull(data.curve)
        for (v in listOf(20.0, 30.0, 40.0)) data.add(v, 0.1*v + 0.001*v*v)
        assertEquals(0.1, data.curve!!.linear, 1e-8)
        assertEquals(0.001, data.curve!!.quadratic, 1e-8)
        data.add(40.0, 30.0)
        assertNull(data.curve)
    }

    @Test fun stopIsAnchoredAtReleaseAndClearsAtRest() {
        step(30.0, true)
        assertNull(step(30.0))
        assertEquals(13.9, step(26.0, x = 10.6)!!.x(), 1e-8)
        assertEquals(13.9, step(20.0, x = 11.0)!!.x(), 1e-8)
        assertNull(step(1.0))
        assertNull(step(12.0))
    }

    @Test fun rotatedReverseStrafeUsesLateralCurve() {
        step(-20.0, true)
        step(-20.0, heading = Math.PI/2)
        assertEquals(8.2, step(-16.0, heading = Math.PI/2)!!.x(), 1e-8)
    }

    @Test fun disturbancesAndInputCancelPrediction() {
        fun brake() {
            step(30.0, true)
            step(30.0)
            assertNotNull(step(25.0))
        }
        brake()
        model.reset()
        assertNull(step(20.0))
        brake()
        assertNull(step(29.0))
        brake()
        assertNull(step(-20.0))
        brake()
        assertNull(step(20.0, true))
        brake()
        repeat(6) { step(25.0) }
        assertNull(step(20.0))
        brake()
        assertNull(step(20.0, gap = 110))
        step(60.0, true)
        step(60.0)
        assertNull(step(45.0))
    }
}

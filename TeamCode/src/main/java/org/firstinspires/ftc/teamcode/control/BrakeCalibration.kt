package org.firstinspires.ftc.teamcode.control

import android.content.Context

/** Read once at INIT. Both axes are saved together on the Robot Controller. */
class BrakeCalibration(context: Context) {
    private val prefs = context.getSharedPreferences("teleop_brake_v1", Context.MODE_PRIVATE)

    fun load(): BrakePrediction? {
        fun read(axis: String) = BrakeCurve(
            prefs.getFloat(axis + "Linear", 0f).toDouble(),
            prefs.getFloat(axis + "Quadratic", 0f).toDouble(),
            prefs.getFloat(axis + "Max", 0f).toDouble()
        )
        val forward = read("forward")
        val strafe = read("strafe")
        return if (forward.valid() && strafe.valid()) BrakePrediction(forward, strafe) else null
    }

    fun loadForward() = BrakeSamples.decode(prefs.getString("forwardSamples", "").orEmpty())
    fun loadStrafe() = BrakeSamples.decode(prefs.getString("strafeSamples", "").orEmpty())

    fun saveProgress(forward: BrakeSamples, strafe: BrakeSamples): Boolean {
        val editor = prefs.edit()
        editor.putString("forwardSamples", forward.encode())
        editor.putString("strafeSamples", strafe.encode())
        fun write(axis: String, curve: BrakeCurve) {
            editor.putFloat(axis + "Linear", curve.linear.toFloat())
            editor.putFloat(axis + "Quadratic", curve.quadratic.toFloat())
            editor.putFloat(axis + "Max", curve.maxSpeed.toFloat())
        }
        val f = forward.curve
        val s = strafe.curve
        val ready = f != null && s != null
        if (f != null && s != null) {
            write("forward", f)
            write("strafe", s)
        }
        editor.apply()
        return ready
    }

    fun clear() = prefs.edit().remove("forwardMax").remove("strafeMax").apply()
}

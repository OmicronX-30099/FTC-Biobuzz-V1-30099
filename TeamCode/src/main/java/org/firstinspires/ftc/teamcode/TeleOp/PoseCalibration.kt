package org.firstinspires.ftc.teamcode.TeleOp

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.Gamepad
import kotlin.math.roundToInt

internal class PoseCalibration(
    private val gardenPose: Pose,
    private val nearFlowerPose: Pose
) {
    private var circleWasPressed = false
    private var psWasPressed = false
    private var leftStickWasPressed = false
    private var rightStickWasPressed = false

    fun seedButtons(gamepad: Gamepad) {
        circleWasPressed = gamepad.circle
        psWasPressed = gamepad.ps
        leftStickWasPressed = gamepad.left_stick_button
        rightStickWasPressed = gamepad.right_stick_button
    }

    /** Returns true for the garden reset, which also clears the shooting trims. */
    fun update(gamepad: Gamepad, follower: Follower): Boolean {
        val circle = gamepad.circle
        val ps = gamepad.ps
        val leftStick = gamepad.left_stick_button
        val rightStick = gamepad.right_stick_button

        val resetGarden = circle && !circleWasPressed
        val resetNearFlower = ps && !psWasPressed
        val resetX = leftStick && !leftStickWasPressed
        val resetY = rightStick && !rightStickWasPressed
        circleWasPressed = circle
        psWasPressed = ps
        leftStickWasPressed = leftStick
        rightStickWasPressed = rightStick

        when {
            resetGarden -> follower.setPose(gardenPose)
            resetNearFlower -> follower.setPose(nearFlowerPose)
            resetX || resetY -> follower.setPose(snapToWalls(follower.pose(), resetX, resetY))
        }
        return resetGarden
    }

    companion object {
        private const val FIELD_SPAN_IN = 141.5
        private const val QUARTER_TURN = Math.PI / 2.0

        // Measured distances from the localization origin to the contact faces.
        private const val MM_PER_INCH = 25.4
        private const val FRONT_IN = 258.0 / MM_PER_INCH
        private const val SIDE_IN = 207.0 / MM_PER_INCH
        private const val REAR_IN = 190.0 / MM_PER_INCH

        fun snapToWalls(pose: Pose, resetX: Boolean, resetY: Boolean): Pose {
            val headingQuadrant = Math.floorMod((pose.heading() / QUARTER_TURN).roundToInt(), 4)
            val x = if (resetX) snapCoordinate(pose.x(), headingQuadrant, 0) else pose.x()
            val y = if (resetY) snapCoordinate(pose.y(), headingQuadrant, 1) else pose.y()
            return Pose(x, y, headingQuadrant * QUARTER_TURN)
        }

        private fun snapCoordinate(
            coordinate: Double, headingQuadrant: Int, positiveWallQuadrant: Int
        ): Double {
            val positiveWall = coordinate > FIELD_SPAN_IN / 2.0
            val wallQuadrant = positiveWallQuadrant + if (positiveWall) 0 else 2
            val offset = when (Math.floorMod(wallQuadrant - headingQuadrant, 4)) {
                0 -> FRONT_IN
                2 -> REAR_IN
                else -> SIDE_IN
            }
            return if (positiveWall) FIELD_SPAN_IN - offset else offset
        }
    }
}

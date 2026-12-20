package org.firstinspires.ftc.teamcode.TeleOp

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.hardware.Gamepad
import kotlin.math.hypot
import kotlin.math.roundToInt

internal class PoseCalibration(
    private val gardenPose: Pose,
    private val nearFlowerPose: Pose
) {
    private var leftBumperWasPressed = false
    private var rightBumperWasPressed = false
    private var crossWasPressed = false

    fun seedButtons(gamepad: Gamepad) {
        leftBumperWasPressed = gamepad.left_bumper
        rightBumperWasPressed = gamepad.right_bumper
        crossWasPressed = gamepad.cross
    }

    /** Returns true for the garden reset, which also clears the shooting trims. */
    fun update(gamepad: Gamepad, follower: Follower): Boolean {
        val circle = gamepad.left_bumper
        val ps = gamepad.right_bumper
        val cross = gamepad.cross

        val resetGarden = circle && !leftBumperWasPressed
        val resetNearFlower = ps && !rightBumperWasPressed
        val resetPose = cross && !crossWasPressed
        leftBumperWasPressed = circle
        rightBumperWasPressed = ps
        crossWasPressed = cross

        when {
            resetGarden -> follower.setPose(gardenPose)
            resetNearFlower -> follower.setPose(nearFlowerPose)
            resetPose -> follower.setPose(snapToWalls(follower.pose()))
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

        fun snapToWalls(pose: Pose): Pose {
            val headingQuadrant = Math.floorMod((pose.heading() / QUARTER_TURN).roundToInt(), 4)
            val x = snapCoordinate(pose.x(), headingQuadrant, 0)
            val y = snapCoordinate(pose.y(), headingQuadrant, 1)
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
        private fun snapCheckpoint(pose: Pose, gardenPose: Pose, flowerPose: Pose): Pose {
            // compare current pose to garden/flower pose, closest distance to one is chosen
            // except if the distance is more than 10 inches
            // you could use this to combine both the garden pose localization and the flower localization buttons
            val gardenDistance = hypot(
                pose.x() - gardenPose.x(),
                pose.y() - gardenPose.y()
            )
            val flowerDistance = hypot(
                pose.x() - flowerPose.x(),
                    pose.y() - flowerPose.y()
            )
            val closeDistance = maxOf(gardenDistance, flowerDistance)
            if (closeDistance > 10) {
                return pose
            }
            return if (closeDistance == flowerDistance) {
                flowerPose
            } else {
                gardenPose
            }
        }
    }
}

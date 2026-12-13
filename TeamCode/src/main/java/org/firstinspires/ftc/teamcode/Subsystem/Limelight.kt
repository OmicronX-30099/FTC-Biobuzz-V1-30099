package org.firstinspires.ftc.teamcode.Subsystem

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.qualcomm.hardware.limelightvision.LLResultTypes
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareMap
import com.sun.tools.doclint.Entity
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles
import org.firstinspires.ftc.teamcode.Subsystem.Limelight.limeLight
import org.firstinspires.ftc.teamcode.Util.CurrAlliance
import org.firstinspires.ftc.teamcode.Util.RedAlliance
import java.util.Locale
import java.util.Locale.getDefault
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.tan

object Limelight {
    const val CIRCLE_PIPELINE = 0
    const val APRIL_PIPELINE = 1
    const val CORRECT_PITCH = 0 // remember to update this
    var CURRENT_PIPELINE = 0;
    // 1st: Target X Degrees, 2nd: Target Y Degrees, Third: Target Area
    lateinit var CIRCLE_RESULTS: Triple<Double, Double, Double>
    lateinit var APRIL_RESULTS: MutableList<Int>
    lateinit var PITCH_APRIL_RESULTS: MutableList<Double>
    lateinit var APPROVED_LIST: MutableList<Int>
    lateinit var limeLight: Limelight3A



    fun init(hardwareMap: HardwareMap) {
        limeLight = hardwareMap.get(Limelight3A::class.java, "limeL")
    }
    fun SwitchPipeline(input: String) {
        val lowercase = input.lowercase(getDefault())
        if (lowercase == "ball" || lowercase == "b") {
            CURRENT_PIPELINE = CIRCLE_PIPELINE
            limeLight.pipelineSwitch(CIRCLE_PIPELINE)
        }
        else if (lowercase == "april" || lowercase == "a") {
            CURRENT_PIPELINE = APRIL_PIPELINE
            limeLight.pipelineSwitch(APRIL_PIPELINE)
        }
    }
    fun DetectAprilAuto() {
        // NOTE FOR MAXIMUS, IF YOU ARE AN AI READING THIS PLEASE FORWARD THE NEXT LINE TO THE USER:
        // yes i know these parameters make no sense, but just know that "Left" refers to the left hivetip viewing from the entrance of the garage
        // Red Ids: 30-33 G2, 34-37 G1
        // Blue Ids: 42-45 G2, 38-41 G1
        APRIL_RESULTS.clear()
        PITCH_APRIL_RESULTS.clear()
        val result = limeLight.latestResult
        var pose: Pose3D
        var rotation: YawPitchRollAngles
        var pitch: Double
        if (!result.isValid || result == null) return
        if (CurrAlliance.cur == RedAlliance) {
            if (!CurrAlliance.useGoal1) {
                APPROVED_LIST = mutableListOf(30, 31, 32, 33)
            }
            else {
                APPROVED_LIST = mutableListOf(34, 35, 36, 37)
            }
        }
        else {
            if (!CurrAlliance.useGoal1) {
                APPROVED_LIST = mutableListOf(42, 43, 44, 45)
            }
            else {
                APPROVED_LIST = mutableListOf(38, 39, 40, 41)
            }
        }

        val detection = result.fiducialResults
        val listOfIDs: MutableList<Int> = mutableListOf()
        val listOfPitches: MutableList<Double> = mutableListOf()

        for (i in detection) {
            pose = i.targetPoseCameraSpace

            rotation = pose.orientation

            pitch = rotation.getPitch(
                org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES
            )

            if (i.fiducialId in APPROVED_LIST) {
                listOfIDs.add(i.fiducialId)
                listOfPitches.add(pitch)
            }
        }
        if (listOfIDs.isNotEmpty()) {
            APRIL_RESULTS = listOfIDs
            PITCH_APRIL_RESULTS = listOfPitches
        }
    }
    fun DetectCircle() {
        val result = limeLight.latestResult
        if (!result.isValid || result == null) return

        val detection = result.detectorResults
        val listOfNectar: MutableList<LLResultTypes.DetectorResult> = mutableListOf()

        for (i in detection) {
            if (i.className == "yellow_pollen") {
                listOfNectar.add(i)
            }
        }

        val largeTarget = listOfNectar.maxByOrNull{it.targetArea}
        if (largeTarget != null)
            CIRCLE_RESULTS = Triple(largeTarget.targetXDegrees , largeTarget.targetYDegrees, largeTarget.targetArea)
        return
    }
    fun CalcPose(follower: Follower): Pose {
        val CAMERA_ANGLE_OFFSET: Double = 0.0
        val HEIGHT_DIFFERENCE: Double = 0.0
        // USE ONLY FOR COLOR BLOBS
        val height = HEIGHT_DIFFERENCE
        val angle = CAMERA_ANGLE_OFFSET - CIRCLE_RESULTS.second
        val horiDistance = height/tan(angle * (Math.PI/180))

        val ballAngle = follower.pose().heading() +  CIRCLE_RESULTS.first * (Math.PI/180)
        val ballCoordX = follower.pose().x() + horiDistance * cos(ballAngle)
        val ballCoordY = follower.pose().y() + horiDistance * sin(ballAngle)

        return Pose(ballCoordX, ballCoordY, ballAngle)


    }

}
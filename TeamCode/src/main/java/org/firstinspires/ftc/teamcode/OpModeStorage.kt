package org.firstinspires.ftc.teamcode

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Encoders

object OpModeStorage {
    var autonomousEndPose: Pose? = null
    var autonomousEndTurretPosition: Encoders.Position? = null
}

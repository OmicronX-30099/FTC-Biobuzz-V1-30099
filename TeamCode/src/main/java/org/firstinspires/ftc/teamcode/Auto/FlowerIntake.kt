package org.firstinspires.ftc.teamcode.Auto

import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.CommandBuilder
import com.pedropathing.ivy.behaviors.EndCondition
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.Subsystem.Flowers

internal fun followFlowerIntake(follower: Follower, path: Path): Command {
    lateinit var lastProgressPose: Pose
    var lastProgressNanos = 0L
    var stalled = false

    val drive = CommandBuilder()
        .setStart {
            follower.follow(path)
            lastProgressPose = follower.pose()
            lastProgressNanos = System.nanoTime()
            stalled = false
        }
        .setDone {
            if (follower.atParametricEnd()) {
                return@setDone true
            }

            val pose = follower.pose()
            val now = System.nanoTime()
            if (pose.distance(lastProgressPose) >= 1.0) {
                lastProgressPose = pose
                lastProgressNanos = now
            }
            stalled = now - lastProgressNanos >= 2_000_000_000L
            stalled
        }
        .setEnd { condition ->
            if (condition == EndCondition.NATURALLY && !stalled) {
                follower.hold(path.endPose())
            } else {
                follower.stop()
            }
        }

    return parallel(drive, sequential(waitMs(300.0), instant { Flowers.setDown(true) }))
}

package org.firstinspires.ftc.teamcode.Auto

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.follower.Follower
import com.pedropathing.ivy.Command
import com.pedropathing.ivy.Scheduler
import com.pedropathing.ivy.Scheduler.schedule
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.commands.Commands.waitUntil
import com.pedropathing.ivy.groups.Groups.parallel
import com.pedropathing.ivy.groups.Groups.race
import com.pedropathing.ivy.groups.Groups.sequential
import com.pedropathing.ivy.pedro.PedroCommands.follow
import com.pedropathing.ivy.pedro.PedroCommands.hold
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.hardware.lynx.LynxModule
import org.firstinspires.ftc.teamcode.Subsystem.Breakbeams
import org.firstinspires.ftc.teamcode.Subsystem.Flowers
import org.firstinspires.ftc.teamcode.Subsystem.Rollers
import org.firstinspires.ftc.teamcode.Subsystem.Shooter
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Turret
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Encoders
import org.firstinspires.ftc.teamcode.Util.CurrAlliance
import org.firstinspires.ftc.teamcode.OpModeStorage
import org.firstinspires.ftc.teamcode.pedro.Constants
import kotlin.math.hypot

@Autonomous(name = "Red Auto Test", group = "Red")
class RedAuto16P: OpMode()  {
    private lateinit var follower: Follower
    private lateinit var fullPathRed: Command
    private lateinit var hubs: List<LynxModule>
    private lateinit var originalHubCachingModes: List<LynxModule.BulkCachingMode>
    private var shooterInitialized = false
    private var rollersInitialized = false
    private var bufferingPose = false
    private var endingPath = false
    private var autoShooting = false
    private var autoIntaking = false
    private var mechanismUpdatesEnabled = false
    private var autoStartNanos = 0L
    private var turretParkStarted = false

    override fun init() {
        OpModeStorage.autonomousEndTurretPosition = null
        Scheduler.reset()
        autoShooting = false
        autoIntaking = false
        mechanismUpdatesEnabled = false
        autoStartNanos = 0L
        turretParkStarted = false
        follower = Constants.create(hardwareMap)
        follower.setPose(start)
        CurrAlliance.Reset()
        Shooter.init(hardwareMap)
        shooterInitialized = true
        Rollers.init(hardwareMap)
        rollersInitialized = true
        Flowers.init(hardwareMap)
        Breakbeams.init(hardwareMap)
        hubs = hardwareMap.getAll(LynxModule::class.java)
        originalHubCachingModes = hubs.map { it.bulkCachingMode }
        hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }

        fullPathRed = sequential(
            waitMs(1500.0),
            shootForOneSecond(),
            parallel(
                setIntaking(true),
                follow(follower, path1())
            ),
            follow(follower, path2()),
            setIntaking(false),
            follow(follower, Paths.path(path3(), path4())),

            parallel(instant { Flowers.setDown(true) },
                race(
                    follow(follower, openPollenIntake()),
                    watchForStall(2)
                )
            ),
            waitMs(500.0),
            shootForOneSecond(),
            setIntaking(true),
            follow(follower, path6()),
            hold(follower, point6),
            waitMs(1000.0),
            setIntaking(false),
            follow(follower, path7()),
            waitMs(500.0),
            shootForOneSecond(),
            follow(follower, path8()),
            follow(follower, path9()),
            follow(follower, path10()),
            parallel(setIntaking(true),
                race (
                    follow(follower, openPollenIntake2())),
                    watchForStall(2)
                ),
            hold(follower, openPollenIntake2),
            waitMs(1000.0),
            setIntaking(false),
            follow(follower, path12()),
            follow(follower, path13()),
            follow(follower, path14()),
            waitMs(500.0),
            shootForOneSecond(stopFlywheelAfterShot = true),
            follow(follower, path15()),
            finishAuto()
        )
    }

    override fun start() {
        hubs.forEach { it.clearBulkCache() }
        autoStartNanos = System.nanoTime()
        Shooter.start()
        mechanismUpdatesEnabled = true
        schedule(fullPathRed)
        super.start()
    }
    override fun loop() {
        hubs.forEach { it.clearBulkCache() }
        follower.update()
        Scheduler.execute()
        Breakbeams.update(System.nanoTime())

        val pose = follower.pose()
        CurrAlliance.SelectGoalForY(pose.y())
        if (!turretParkStarted && autoStartNanos != 0L &&
            System.nanoTime() - autoStartNanos >= 27_500_000_000L) {
            Shooter.forceTurretZero = true
            Turret.parkAtZero()
            turretParkStarted = true
        }
        if (mechanismUpdatesEnabled) {
            Shooter.update(pose)
            Shooter.setGate(autoShooting)
            Rollers.update(if (autoIntaking) 1.0f else 0.0f, 0.0f, Shooter.gateOpen)
        } else {
            Shooter.updateAutoFlywheelStop()
            if (turretParkStarted) Turret.updateToDegrees(0.0)
        }

        telemetry.addData("x", pose.x())
        telemetry.addData("y", pose.y())
        telemetry.addData("heading", pose.heading())
        telemetry.addData("Shooting", autoShooting)
        telemetry.addData("Intaking", autoIntaking)
        telemetry.addData("Turret target / angle / power", "%.1f / %.1f / %.2f",
            Turret.targetDegrees, Encoders.trueDegrees, Turret.motorPower)
        telemetry.addData("Flower intake", if (Flowers.isDown) "Down" else "Up")
        telemetry.addData("Balls", Breakbeams.ballCount)
        telemetry.addData("Shooter velocity (ticks/s)", "%.1f", Shooter.shooterVelocity)

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint())
            telemetry.addData("Path number", follower.pathIndex())
        }

        telemetry.update()
    }

    override fun stop() {
        if (::follower.isInitialized) OpModeStorage.autonomousEndPose = follower.pose()
        Scheduler.reset()
        autoShooting = false
        autoIntaking = false
        mechanismUpdatesEnabled = false
        try {
            if (shooterInitialized) {
                Shooter.stop()
                if (autoStartNanos != 0L) {
                    hubs.forEach { it.clearBulkCache() }
                    OpModeStorage.autonomousEndTurretPosition = Encoders.capturePosition()
                }
            }
        } finally {
            try {
                if (rollersInitialized) Rollers.stop()
            } finally {
                if (::hubs.isInitialized && ::originalHubCachingModes.isInitialized) {
                    hubs.forEachIndexed { i, hub -> hub.bulkCachingMode = originalHubCachingModes[i] }
                }
            }
        }
    }

    private fun shootForOneSecond(stopFlywheelAfterShot: Boolean = false): Command = sequential(
        instant { autoShooting = true },
        waitMs(1000.0),
        instant {
            autoShooting = false
            if (stopFlywheelAfterShot) Shooter.targetAutoFlywheelZero()
        }
    )

    private fun watchForStall(waitSec: Int): Command {
        val wait = waitSec.toLong() * 1_000_000_000L
        var lastX = 0.0
        var lastY = 0.0
        var lastProgressNanos = 0L
        var wasNearEndpoint = false

        return sequential(
            instant {
                val pose = follower.pose()
                lastX = pose.x()
                lastY = pose.y()
                lastProgressNanos = System.nanoTime()
                wasNearEndpoint = false
            },
            waitUntil {
                val now = System.nanoTime()
                val pose = follower.pose()
                val nearEndpoint = follower.distanceToEndpoint() < 10.0

                if (!nearEndpoint) {
                    // Only watch for a stall once we're near the target.
                    lastX = pose.x()
                    lastY = pose.y()
                    lastProgressNanos = now
                    wasNearEndpoint = false
                } else if (!wasNearEndpoint) {
                    // Start the two-second timer when we enter the target area.
                    lastX = pose.x()
                    lastY = pose.y()
                    lastProgressNanos = now
                    wasNearEndpoint = true
                } else if (hypot(pose.x() - lastX, pose.y() - lastY) >= 1.0) {
                    // Movement of at least 1 inch counts as progress.
                    lastX = pose.x()
                    lastY = pose.y()
                    lastProgressNanos = now
                }

                wasNearEndpoint &&
                        now - lastProgressNanos >= wait
            }
        )
    }

    private fun setIntaking(active: Boolean): Command = instant {
        autoIntaking = active
    }

    private fun finishAuto(): Command = instant {
        autoShooting = false
        autoIntaking = false
        Shooter.stopAimingAndFeeding()
        if (turretParkStarted) {
            Turret.parkAtZero()
        }
        Rollers.stop()
        mechanismUpdatesEnabled = false
    }
    private val poseFactory = PoseFactory.degrees()

    private val start = poseFactory.of(54.4, 7.3, 180.0)
    private val path1 = poseFactory.of(10.5, 7.3, 180.0)
    private val point2Start = poseFactory.of(10.5, 7.3, 180.0)
    private val point2 = poseFactory.of(24.0, 15.0, 90.0)
    private val point3 = poseFactory.of(24.0, 80.0, 90.0)
    private val point4 = poseFactory.of(48.0, 115.0, 36.1373)
    private val point4Control1 = poseFactory.of(24.3341, 97.8072, 0.0)
    private val openPollenIntakeStart = poseFactory.of(48.0, 115.0, 35.0)
    private val openPollenIntake = poseFactory.of(64.0, 128.0, 90.0)
    private val point6 = poseFactory.of(48.0, 126.4, 90.0)
    private val point6Control1 = poseFactory.of(50.0, 100.0, 0.0)
    private val point7 = poseFactory.of(64.0, 128.0, 90.0)
    private val point7Control1 = poseFactory.of(50.0, 100.0, 0.0)
    private val point8 = poseFactory.of(30.0, 90.0, 90.0)
    private val point9 = poseFactory.of(27.0, 61.5, 90.0)
    private val point10Start = poseFactory.of(27.0, 61.5, 90.0)
    private val point10 = poseFactory.of(27.0, 47.5, 180.0)
    private val openPollenIntake2 = poseFactory.of(15.7, 47.9, 180.0)
    private val point12Start = poseFactory.of(15.7, 47.9, 180.0)
    private val point12 = poseFactory.of(27.3655, 57.0258, 90.0)
    private val point13 = poseFactory.of(28.0, 111.0, 90.0)
    private val point14 = poseFactory.of(64.0, 128.0, 90.0)
    private val path15 = poseFactory.of(10.0, 105.0, 90.0)

    fun path1(): Path = Paths.line(start, path1).constant(path1)
        .with(Constants.foresightConfig.maxPathSpeed.at(0.5))

    fun path2(): Path = Paths.line(point2Start, point2).linear(point2Start, point2)

    fun path3(): Path = Paths.line(point2, point3).constant(point3)

    fun path4(): Path = Paths.curve(point3, point4Control1, point4).tangent()

    fun openPollenIntake(): Path = Paths.line(openPollenIntakeStart, openPollenIntake).linear(openPollenIntakeStart, openPollenIntake)

    fun path6(): Path = Paths.curve(openPollenIntake, point6Control1, point6).constant(point6)
        .with(Constants.foresightConfig.maxPathSpeed.at(0.5))

    fun path7(): Path = Paths.curve(point6, point7Control1, point7).constant(point7)

    fun path8(): Path = Paths.line(point7, point8).constant(point8)

    fun path9(): Path = Paths.line(point8, point9).constant(point9)

    fun path10(): Path = Paths.line(point10Start, point10).linear(point10Start, point10)

    fun openPollenIntake2(): Path = Paths.line(point10, openPollenIntake2).constant(openPollenIntake2)
        .with(Constants.foresightConfig.maxPathSpeed.at(0.5))

    fun path12(): Path = Paths.line(point12Start, point12).linear(point12Start, point12)

    fun path13(): Path = Paths.line(point12, point13).constant(point13)

    fun path14(): Path = Paths.line(point13, point14).constant(point14)

    fun path15(): Path = Paths.line(point14, path15).constant(path15)
    fun followPath(pedroPath: Path): Command {
        return Command.build()
            .setStart() {
                follower.follow(pedroPath)
            }
    }
}

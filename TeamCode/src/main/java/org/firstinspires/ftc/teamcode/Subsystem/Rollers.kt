package org.firstinspires.ftc.teamcode.Subsystem

import com.pedropathing.ivy.Command
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.Gamepad
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit
import kotlin.math.abs

object Rollers {
    const val INTAKE_POWER = 1.0
    const val SHOOTING_POWER = 0.45
    const val REVERSE_VELOCITY_TPS = -800.0
    private const val MAX_INTAKE_CURRENT_AMPS = 10.0
    private const val CURRENT_LIMIT_RUMBLE_MS = 100
    var POWER_EPSILON = 0.01
    var rollBool: Boolean = false
    // full Intake includes both rollers & transfer
    var intakePower: Double = 0.0
    var intakeVelocityTPS: Double = 0.0
        private set
    var intakeCurrentLimitTripped = false
        private set
    private var velocityControlActive = false
    lateinit var fullIntake1: DcMotorEx
    lateinit var fullIntake2: DcMotorEx
    fun init(hardwareMap: HardwareMap) {
        init(hardwareMap.get(DcMotorEx::class.java, "left_intake"),
            hardwareMap.get(DcMotorEx::class.java, "right_intake"))
    }

    fun init(leftIntake: DcMotorEx, rightIntake: DcMotorEx) {
        fullIntake1 = leftIntake
        fullIntake1.direction = DcMotorSimple.Direction.FORWARD
        fullIntake2 = rightIntake
        fullIntake2.direction = DcMotorSimple.Direction.REVERSE
        fullIntake1.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        fullIntake2.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        velocityControlActive = false
        intakeVelocityTPS = 0.0
        rollBool = false
        stop()
        // An alert covers a single motor; the summed readings cover shared loads.
        fullIntake1.setCurrentAlert(MAX_INTAKE_CURRENT_AMPS, CurrentUnit.AMPS)
        fullIntake2.setCurrentAlert(MAX_INTAKE_CURRENT_AMPS, CurrentUnit.AMPS)
    }

    fun stop() {
        intakeCurrentLimitTripped = false
        if (velocityControlActive) {
            setPower(0.0)
            return
        }
        intakePower = 0.0
        fullIntake1.power = 0.0
        fullIntake2.power = 0.0
    }

    fun update(gamepad: Gamepad, gateOpen: Boolean) {
        val wasTripped = intakeCurrentLimitTripped
        update(gamepad.right_trigger, gamepad.left_trigger, gateOpen)
        if (!wasTripped && intakeCurrentLimitTripped) gamepad.rumble(CURRENT_LIMIT_RUMBLE_MS)
    }

    /** Shooting takes priority over reverse, then intake; released controls stop both motors. */
    fun update(rightTrigger: Float, leftTrigger: Float, gateOpen: Boolean) {
        when {
            gateOpen -> setPower(SHOOTING_POWER)
            leftTrigger > 0.2f -> setVelocity(REVERSE_VELOCITY_TPS)
            rightTrigger > 0.2f -> setPower(INTAKE_POWER)
            else -> setPower(0.0)
        }
    }

    private fun isIntakeOverCurrent(): Boolean {
        if (intakeCurrentLimitTripped) return true
        val combinedCurrent = abs(fullIntake1.getCurrent(CurrentUnit.AMPS)) +
            abs(fullIntake2.getCurrent(CurrentUnit.AMPS))
        intakeCurrentLimitTripped = !combinedCurrent.isFinite() ||
            combinedCurrent > MAX_INTAKE_CURRENT_AMPS ||
            fullIntake1.isOverCurrent || fullIntake2.isOverCurrent
        return intakeCurrentLimitTripped
    }

    private fun setVelocity(ticksPerSecond: Double) {
        intakeCurrentLimitTripped = false // This path only commands reverse.
        if (!velocityControlActive) {
            fullIntake1.mode = DcMotor.RunMode.RUN_USING_ENCODER
            fullIntake2.mode = DcMotor.RunMode.RUN_USING_ENCODER
            velocityControlActive = true
            intakeVelocityTPS = 0.0
        }

        intakePower = 0.0
        if (intakeVelocityTPS == ticksPerSecond) return
        fullIntake1.velocity = ticksPerSecond
        fullIntake2.velocity = ticksPerSecond
        intakeVelocityTPS = ticksPerSecond
    }

    // usually gonna be at 1.0 power
    fun changePow(iPow: Double): Command {
        return Command.build()
            .setStart{
                setPower(iPow)
            }
    }

    // Continuous controls can apply power directly without allocating a command each loop.
    @JvmOverloads
    fun setPower(iPow: Double, maxPower: Double = 1.0, powerEpsilon: Double = POWER_EPSILON) {
        val requestedPower = iPow.coerceIn(-maxPower, maxPower)
        if (requestedPower <= 0.0) intakeCurrentLimitTripped = false
        val power = if (requestedPower > 0.0 && isIntakeOverCurrent()) 0.0 else requestedPower
        val wasVelocityControlActive = velocityControlActive
        if (wasVelocityControlActive) {
            fullIntake1.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            fullIntake2.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
            velocityControlActive = false
            intakeVelocityTPS = 0.0
            intakePower = power
            fullIntake1.power = power
            fullIntake2.power = power
            return
        }
        // Enforce a lowered limit even when the change is smaller than POWER_EPSILON.
        interChangePow(power, abs(intakePower) > maxPower, powerEpsilon)
    }

    private fun interChangePow(iPow: Double, force: Boolean, powerEpsilon: Double) {
        // Skip insignificant manual changes while always allowing a stop.
        if (iPow == intakePower) return
        if (!force && iPow != 0.0 && abs(intakePower - iPow) <= powerEpsilon) return
        intakePower = iPow
        fullIntake1.power = iPow
        fullIntake2.power = iPow
    }
}

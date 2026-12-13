package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
@TeleOp(name = "Dashboard Motor Power", group = "Tests")
public class DashboardMotorPower extends OpMode {
    public static volatile double FRONT_POWER = 1.0;
    public static volatile double BACK_POWER = 1.0;

    private DcMotorEx frontMotor;
    private DcMotorEx backMotor;
    private boolean frontFullPower;
    private boolean squareWasPressed;
    private boolean frontTriggerNeedsRelease;

    @Override
    public void init() {
        FRONT_POWER = 0.5;
        BACK_POWER = 0.9;

        frontMotor = hardwareMap.get(DcMotorEx.class, "left_motor");
        backMotor = hardwareMap.get(DcMotorEx.class, "right_motor");
        frontMotor.setPower(0.0);
        backMotor.setPower(0.0);
        frontMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Set FRONT_POWER and BACK_POWER in Dashboard. Right trigger applies positive power, left applies negative power.");
        telemetry.addLine("Square toggles the front motor between full power and stopped.");
        telemetry.update();
    }

    @Override
    public void start() {
        frontFullPower = false;
        squareWasPressed = gamepad1.square;
        frontTriggerNeedsRelease = false;
    }

    @Override
    public void loop() {
        boolean squarePressed = gamepad1.square;
        if (squarePressed && !squareWasPressed) {
            frontFullPower = !frontFullPower;
            frontTriggerNeedsRelease = !frontFullPower;
        }
        squareWasPressed = squarePressed;

        double rightTrigger = gamepad1.right_trigger;
        double leftTrigger = gamepad1.left_trigger;
        if (rightTrigger == 0.0 && leftTrigger == 0.0) {
            frontTriggerNeedsRelease = false;
        }

        double triggerPower = rightTrigger - leftTrigger;
        double frontPower = frontTriggerNeedsRelease ? 0.0 : triggerPower * powerMagnitude(FRONT_POWER);
        if (frontFullPower) {
            frontPower = 1.0;
        }
        double backPower = triggerPower * powerMagnitude(BACK_POWER);
        frontMotor.setPower(frontPower);
        backMotor.setPower(backPower);

        telemetry.addData("Front power (left_motor)", frontPower);
        telemetry.addData("Front current (A)", frontMotor.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Back power (right_motor)", backPower);
        telemetry.addData("Back current (A)", backMotor.getCurrent(CurrentUnit.AMPS));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (frontMotor != null) {
            frontMotor.setPower(0.0);
        }
        if (backMotor != null) {
            backMotor.setPower(0.0);
        }
    }

    private static double powerMagnitude(double requestedPower) {
        return Double.isFinite(requestedPower) ? Range.clip(Math.abs(requestedPower), 0.0, 1.0) : 0.0;
    }
}

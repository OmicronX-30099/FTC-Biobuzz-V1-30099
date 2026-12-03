package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

@Config
@TeleOp(name = "Dashboard Motor Power", group = "Tests")
public class DashboardMotorPower extends OpMode {
    public static volatile double FRONT_POWER = 0.0;
    public static volatile double BACK_POWER = 0.0;

    private DcMotor frontMotor;
    private DcMotor backMotor;

    @Override
    public void init() {
        FRONT_POWER = 0.0;
        BACK_POWER = 0.0;

        frontMotor = hardwareMap.get(DcMotor.class, "left_motor");
        backMotor = hardwareMap.get(DcMotor.class, "right_motor");
        frontMotor.setPower(0.0);
        backMotor.setPower(0.0);
        frontMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addLine("Press START to apply FRONT_POWER and BACK_POWER from DashboardMotorPower.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double frontPower = motorPower(FRONT_POWER);
        double backPower = motorPower(BACK_POWER);
        frontMotor.setPower(frontPower);
        backMotor.setPower(backPower);

        telemetry.addData("Front power (left_motor)", frontPower);
        telemetry.addData("Back power (right_motor)", backPower);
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

    private static double motorPower(double requestedPower) {
        return Double.isFinite(requestedPower) ? Range.clip(requestedPower, -1.0, 1.0) : 0.0;
    }
}

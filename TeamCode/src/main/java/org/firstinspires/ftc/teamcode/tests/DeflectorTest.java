package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;

/** Tests a mechanically linked shooter pair using one encoder and one PSV controller. */
@Config
@TeleOp(name = "Deflector Test", group = "Tests")
public class DeflectorTest extends LinearOpMode {
    public static volatile double TARGET_VELOCITY_TPS = 0.0;
    public static volatile double KP = ShooterVelocityController.DEFAULT_KP;
    public static volatile double KS = ShooterVelocityController.DEFAULT_KS;
    public static volatile double KV = ShooterVelocityController.DEFAULT_KV;

    private static final long TELEMETRY_INTERVAL_NS = 100_000_000L;

    @Override
    public void runOpMode() {
        DcMotorEx left = hardwareMap.get(DcMotorEx.class, "left_motor");
        DcMotorEx right = hardwareMap.get(DcMotorEx.class, "right_motor");

        try {
            configureMotor(left, DcMotorSimple.Direction.FORWARD);
            configureMotor(right, DcMotorSimple.Direction.REVERSE);
            FtcDashboard dashboard = FtcDashboard.getInstance();
            telemetry.addLine("Tune KP, KS, KV and TARGET_VELOCITY_TPS under DeflectorTest in Dashboard.");
            telemetry.addLine("Set the target to zero to stop both motors.");
            telemetry.update();

            waitForStart();
            long lastTelemetryNanos = 0;
            while (opModeIsActive()) {
                double target = Math.max(0.0, TARGET_VELOCITY_TPS);
                // Either shaft may supply the encoder signal. Regulate its speed magnitude.
                double measured = Math.abs(left.getVelocity());
                double power = ShooterVelocityController.calculate(target, measured, KP, KS, KV);
                left.setPower(power);
                right.setPower(power);

                long now = System.nanoTime();
                if (now - lastTelemetryNanos >= TELEMETRY_INTERVAL_NS) {
                    lastTelemetryNanos = now;
                    TelemetryPacket packet = new TelemetryPacket();
                    packet.put("Target velocity (ticks/s)", target);
                    packet.put("Current velocity (ticks/s)", measured);
                    packet.put("Motor power", power);
                    dashboard.sendTelemetryPacket(packet);
                }
            }
        } finally {
            try {
                left.setPower(0.0);
            } finally {
                right.setPower(0.0);
            }
        }
    }

    private static void configureMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }
}

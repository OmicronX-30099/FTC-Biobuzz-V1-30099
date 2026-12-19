package org.firstinspires.ftc.teamcode.Subsystem;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Subsystem.Turret.Flywheel;
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Turret;
import org.firstinspires.ftc.teamcode.Subsystem.Turret.Encoders;
import org.firstinspires.ftc.teamcode.Subsystem.Turret.TurretConfig;
import org.firstinspires.ftc.teamcode.Util.CurrAlliance;
import org.firstinspires.ftc.teamcode.Util.ServoPositions;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

import static org.junit.Assert.*;

public class SubsystemRegressionTest {
    @After
    public void clearCommands() {
        Scheduler.reset();
    }

    @Test
    public void loadingSubsystemsDoesNotReadBlocksHardwareMap() {
        assertFalse(Shooter.INSTANCE.getGateOpen());
        assertNotNull(Constants.drivetrainConfig);
        assertEquals(0.42, Flywheel.INSTANCE.calculate(1000, 1000, 0.003, 0.04, 0.00038), 1e-12);
    }

    @Test
    public void driveInitializesAndBrakesAllFourMotors() {
        TestHardware hardware = new TestHardware();
        MecanumDrive.INSTANCE.init(hardware);
        MecanumDrive.INSTANCE.setBrake(true);
        MecanumDrive.INSTANCE.drive(0.5, 0.0, 0.0);
        for (String name : new String[]{"flDrive", "frDrive", "blDrive", "brDrive"}) {
            Device motor = hardware.devices.get(name);
            assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.values.get("Mode"));
            assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, motor.values.get("ZeroPowerBehavior"));
            assertEquals(0.5, motor.number("Power"), 0.0);
        }
        assertEquals(DcMotorSimple.Direction.REVERSE, hardware.devices.get("flDrive").values.get("Direction"));
        assertEquals(DcMotorSimple.Direction.FORWARD, hardware.devices.get("frDrive").values.get("Direction"));
        MecanumDrive.INSTANCE.setBrake(false);
        MecanumDrive.INSTANCE.stop();
        for (String name : new String[]{"flDrive", "frDrive", "blDrive", "brDrive"}) {
            assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, hardware.devices.get(name).values.get("ZeroPowerBehavior"));
            assertEquals(0.0, hardware.devices.get(name).number("Power"), 0.0);
        }
    }

    @Test
    public void intakeCommandsRunInBothDirectionsAndResetBetweenRuns() {
        TestHardware hardware = new TestHardware();
        Rollers.INSTANCE.init(hardware);
        for (double power : new double[]{0.75, -0.5, 0.0, 0.75}) {
            Rollers.INSTANCE.changePow(power).schedule();
            Scheduler.execute();
            assertEquals(power, hardware.devices.get("left_intake").number("Power"), 0.0);
            assertEquals(power, hardware.devices.get("right_intake").number("Power"), 0.0);
        }
        Rollers.INSTANCE.stop();
        assertEquals(0.0, hardware.devices.get("left_intake").number("Power"), 0.0);
        TestHardware nextRun = new TestHardware();
        Rollers.INSTANCE.init(nextRun);
        Rollers.INSTANCE.changePow(0.75).schedule();
        Scheduler.execute();
        assertEquals(0.75, nextRun.devices.get("left_intake").number("Power"), 0.0);
    }

    @Test
    public void directIntakeControlSkipsDuplicatesAndStillStopsAtLowPower() {
        TestHardware hardware = new TestHardware();
        Rollers.INSTANCE.init(hardware);
        Device motor = hardware.devices.get("left_intake");
        Rollers.INSTANCE.setPower(0.75);
        int writes = motor.calls("setPower");
        Rollers.INSTANCE.setPower(0.75);
        assertEquals(writes, motor.calls("setPower"));
        Rollers.INSTANCE.setPower(-0.5);
        assertEquals(-0.5, motor.number("Power"), 0.0);
        Rollers.INSTANCE.setPower(0.015);
        Rollers.INSTANCE.setPower(0.004);
        assertEquals(0.004, motor.number("Power"), 0.0);
        Rollers.INSTANCE.setPower(0.0);
        assertEquals(0.0, motor.number("Power"), 0.0);
        assertEquals(0.0, hardware.devices.get("right_intake").number("Power"), 0.0);
    }

    @Test
    public void intakeLimitAppliesImmediatelyAndRestoresFullPower() {
        TestHardware hardware = new TestHardware();
        Rollers.INSTANCE.init(hardware);
        for (double direction : new double[]{1.0, -1.0}) {
            Rollers.INSTANCE.setPower(direction * 0.505);
            assertEquals(direction * 0.505, hardware.devices.get("left_intake").number("Power"), 0.0);
            Rollers.INSTANCE.setPower(direction * 0.505, 0.5);
            assertEquals(direction * 0.5, hardware.devices.get("left_intake").number("Power"), 0.0);
            assertEquals(direction * 0.5, hardware.devices.get("right_intake").number("Power"), 0.0);
            Rollers.INSTANCE.setPower(direction, 0.5);
            assertEquals(direction * 0.5, hardware.devices.get("left_intake").number("Power"), 0.0);
            Rollers.INSTANCE.setPower(direction * 0.4, 0.5);
            assertEquals(direction * 0.4, hardware.devices.get("left_intake").number("Power"), 0.0);
            Rollers.INSTANCE.setPower(direction, 1.0);
            assertEquals(direction, hardware.devices.get("left_intake").number("Power"), 0.0);
            Rollers.INSTANCE.setPower(0.0, 0.5);
            assertEquals(0.0, hardware.devices.get("left_intake").number("Power"), 0.0);
            assertEquals(0.0, hardware.devices.get("right_intake").number("Power"), 0.0);
        }
    }

    @Test
    public void rollersPrioritizeShootingThenReverseAndRestorePowerMode() {
        TestHardware hardware = new TestHardware();
        Rollers.INSTANCE.init(hardware);
        Device left = hardware.devices.get("left_intake");
        Device right = hardware.devices.get("right_intake");
        assertEquals(DcMotorSimple.Direction.FORWARD, left.values.get("Direction"));
        assertEquals(DcMotorSimple.Direction.REVERSE, right.values.get("Direction"));
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, left.values.get("Mode"));
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, right.values.get("Mode"));
        float[][] inputs = {{0.2f, 0.2f}, {0.2001f, 0}, {1, 0}, {0, 0.2001f}, {1, 1}, {0, 0}};
        double[] powers = {0, 1, 1, 0, 0, 0};
        for (int i = 0; i < inputs.length; i++) {
            Rollers.INSTANCE.update(inputs[i][0], inputs[i][1], false);
            for (Device motor : new Device[]{left, right}) {
                if (inputs[i][1] > 0.2f) {
                    assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, motor.values.get("Mode"));
                    assertEquals(Rollers.REVERSE_VELOCITY_TPS, motor.number("Velocity"), 0);
                } else {
                    assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.values.get("Mode"));
                    assertEquals(powers[i], motor.number("Power"), 0);
                }
            }
            Rollers.INSTANCE.update(inputs[i][0], inputs[i][1], true);
            for (Device motor : new Device[]{left, right}) {
                assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.values.get("Mode"));
                assertEquals(Rollers.SHOOTING_POWER, motor.number("Power"), 0);
            }
        }
        Rollers.INSTANCE.update(0, 0, false);
        assertEquals(0, left.number("Power"), 0);
        assertEquals(0, right.number("Power"), 0);
        Rollers.INSTANCE.update(0, 1, false);
        Rollers.INSTANCE.stop();
        assertEquals(0, left.number("Power"), 0);
        assertEquals(0, right.number("Power"), 0);
        assertEquals(0, Rollers.INSTANCE.getIntakeVelocityTPS(), 0);
        assertEquals(0, left.calls("getVelocity"));
        assertEquals(0, right.calls("getVelocity"));
    }
    @Test
    public void driveSkipsDuplicateWritesWithoutLosingSmallInputChanges() {
        TestHardware hardware = new TestHardware();
        MecanumDrive.INSTANCE.init(hardware);
        MecanumDrive.INSTANCE.drive(0.5, 0.0, 0.0);
        Device motor = hardware.devices.get("flDrive");
        int writes = motor.calls("setPower");
        MecanumDrive.INSTANCE.drive(0.5, 0.0, 0.0);
        assertEquals(writes, motor.calls("setPower"));
        MecanumDrive.INSTANCE.drive(0.500001, 0.0, 0.0);
        assertEquals(writes + 1, motor.calls("setPower"));
        assertEquals(0.500001, motor.number("Power"), 0.0);
        MecanumDrive.INSTANCE.stop();
        MecanumDrive.INSTANCE.stop();
        assertEquals(writes + 3, motor.calls("setPower"));
        assertEquals(0.0, motor.number("Power"), 0.0);
        TestHardware nextRun = new TestHardware();
        MecanumDrive.INSTANCE.init(nextRun);
        MecanumDrive.INSTANCE.drive(0.500001, 0.0, 0.0);
        assertEquals(0.500001, nextRun.devices.get("flDrive").number("Power"), 0.0);
    }

    @Test
    public void shooterReadsVelocityOncePerUpdateAndKeepsFeedbackLive() {
        TestHardware hardware = new TestHardware();
        Shooter.INSTANCE.init(hardware);
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        try {
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(70.0, 0.0));
            Device motor = hardware.devices.get("shooter");
            int initialVelocityReads = motor.calls("getVelocity");
            motor.values.put("Velocity", 985.48178);
            Shooter.INSTANCE.update(new Pose(0.0, 0.0));
            assertEquals(initialVelocityReads + 1, motor.calls("getVelocity"));
            assertEquals(0, motor.calls("getPower"));
            assertEquals(motor.number("Power"), Shooter.INSTANCE.getShooterPow(), 0.0);
            motor.values.put("Velocity", 0.0);
            Shooter.INSTANCE.update(new Pose(0.0, 0.0));
            assertEquals(initialVelocityReads + 2, motor.calls("getVelocity"));
            assertEquals(1.0, motor.number("Power"), 0.0);
            assertEquals(0.0, Shooter.INSTANCE.getShooterVelocity(), 0.0);
        } finally {
            Shooter.INSTANCE.stop();
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void turretUsesCorrectedRobotHeadingWithoutAdditionalAimTrim() {
        TestHardware hardware = new TestHardware();
        Turret.INSTANCE.init(hardware);
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        try {
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(10, 0));
            Turret.INSTANCE.start();
            Turret.INSTANCE.update(new Pose(0, 0, Math.toRadians(2)));
            assertEquals(2, Turret.INSTANCE.getTargetDegrees(), 1e-9);
            Turret.INSTANCE.update(new Pose(0, 0, 0));
            assertEquals(0, Turret.INSTANCE.getTargetDegrees(), 1e-9);
        } finally {
            Turret.INSTANCE.stop();
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void shooterVelocityOffsetAddsToBaseShotClipsAtZeroAndCannotOverrideInvalidData() {
        boolean savedAuto = Flywheel.AUTO_DISTANCE_SHOT;
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        try {
            Flywheel.AUTO_DISTANCE_SHOT = true;
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(10, 10));
            TestHardware hardware = new TestHardware();
            Shooter.INSTANCE.init(hardware);
            Pose pose = new Pose(80, 10);
            Shooter.INSTANCE.update(pose, 40);
            assertEquals(1520, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            Shooter.INSTANCE.update(pose, -20);
            assertEquals(1460, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            Shooter.INSTANCE.update(pose, -2000);
            assertEquals(0, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            Shooter.INSTANCE.update(new Pose(Double.NaN, 10), 2000);
            assertEquals(0, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            Shooter.INSTANCE.update(pose);
            assertEquals(1480, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            Shooter.INSTANCE.update(pose, 300);
            assertEquals(1740, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
        } finally {
            Shooter.INSTANCE.stop();
            Flywheel.AUTO_DISTANCE_SHOT = savedAuto;
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void finalAutoShotRegulatesZeroTPSWithoutSwitchingMotorModes() {
        TestHardware hardware = new TestHardware();
        double savedTarget = Shooter.INSTANCE.getAutoFlywheel();
        double savedHood = Shooter.INSTANCE.getAutoHood();
        double savedKP = Flywheel.KP;
        boolean savedVoltageCompensation = Flywheel.VOLTAGE_COMPENSATION_ENABLED;
        try {
            Flywheel.KP = 0.005;
            Flywheel.VOLTAGE_COMPENSATION_ENABLED = false;
            Shooter.INSTANCE.init(hardware);
            Shooter.INSTANCE.toggleMode(Shooter.Mode.AUTO);
            Shooter.INSTANCE.setAutoFlywheel(1480);
            Shooter.INSTANCE.setAutoHood(ServoPositions.HOOD_DEFAULT);
            Device motor = hardware.devices.get("shooter");
            Pose pose = new Pose(70, 70);
            Shooter.INSTANCE.update(pose);
            assertTrue(motor.number("Power") > 0.0);

            Shooter.INSTANCE.targetAutoFlywheelZero();
            motor.values.put("Velocity", 1300.0);
            Shooter.INSTANCE.update(pose);
            assertEquals(0.0, Flywheel.INSTANCE.getFlyWheelVelo(), 0.0);
            assertEquals(-1.0, motor.number("Power"), 0.0);
            assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.values.get("Mode"));
            assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.values.get("ZeroPowerBehavior"));

            motor.values.put("Velocity", 150.0);
            Shooter.INSTANCE.update(pose);
            assertEquals(-0.75, motor.number("Power"), 1e-9);
            motor.values.put("Velocity", 0.0);
            Shooter.INSTANCE.update(pose);
            assertEquals(0.0, motor.number("Power"), 0.0);

            motor.values.put("Velocity", -40.0);
            Shooter.INSTANCE.updateAutoFlywheelStop();
            assertEquals(0.2, motor.number("Power"), 1e-9);
            Shooter.INSTANCE.stop();
            Shooter.INSTANCE.updateAutoFlywheelStop();
            assertEquals(0.0, motor.number("Power"), 0.0);
            assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.values.get("ZeroPowerBehavior"));
        } finally {
            Shooter.INSTANCE.stop();
            Shooter.INSTANCE.toggleMode(Shooter.Mode.NORMAL);
            Shooter.INSTANCE.setAutoFlywheel(savedTarget);
            Shooter.INSTANCE.setAutoHood(savedHood);
            Flywheel.KP = savedKP;
            Flywheel.VOLTAGE_COMPENSATION_ENABLED = savedVoltageCompensation;
        }
    }

    @Test
    public void minimumGateRangeUsesMeasuredPoseAndRumblesOncePerBlockedPress() {
        TestHardware hardware = new TestHardware();
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        boolean savedAuto = Flywheel.AUTO_DISTANCE_SHOT;
        double savedVelocity = Shooter.INSTANCE.getAutoFlywheel();
        double savedHood = Shooter.INSTANCE.getAutoHood();
        RecordingGamepad gamepad = new RecordingGamepad();
        Shooter.INSTANCE.init(hardware);
        Rollers.INSTANCE.init(hardware);
        try {
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(10, 10));
            Flywheel.AUTO_DISTANCE_SHOT = true;
            Shooter.INSTANCE.setAutoFlywheel(1740);
            Shooter.INSTANCE.setAutoHood(ServoPositions.HOOD_DEFAULT);
            for (Shooter.Mode mode : new Shooter.Mode[]{Shooter.Mode.NORMAL, Shooter.Mode.AUTO}) {
                Shooter.INSTANCE.toggleMode(mode);
                int previousRumbles = gamepad.rumbleCount;
                Shooter.INSTANCE.update(new Pose(43, 10), 500);
                assertEquals(1740, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
                assertTrue(Shooter.INSTANCE.getShooterPow() > 0.0);
                gamepad.left_bumper = true;
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
                assertTrue(Shooter.INSTANCE.getGateOpen());
                assertEquals(previousRumbles, gamepad.rumbleCount);
                Rollers.INSTANCE.update(0, 0, Shooter.INSTANCE.getGateOpen());
                assertEquals(Rollers.SHOOTING_POWER, Rollers.INSTANCE.getIntakePower(), 0);

                // Moving away can put the predicted shot pose beyond 33 inches.
                Shooter.INSTANCE.updateWithMotion(new Pose(42, 10), 30, 0, 0, 500, 0);
                assertTrue(Flywheel.INSTANCE.getDistanceToGoalInches() > 33);
                assertFalse(Shooter.INSTANCE.getGateOpen());
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
                assertEquals(previousRumbles, gamepad.rumbleCount);
                gamepad.left_bumper = false;
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
                gamepad.left_bumper = true;
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
                assertEquals(previousRumbles + 1, gamepad.rumbleCount);
                assertEquals(100, gamepad.rumbleDuration);
                assertFalse(Shooter.INSTANCE.getGateOpen());
                assertEquals(ServoPositions.GATE_CLOSED, hardware.devices.get("gate").number("Position"), 0);
                assertEquals(1740, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
                assertTrue(hardware.devices.get("shooter").number("Power") > 0.0);
                Rollers.INSTANCE.update(0, 0, Shooter.INSTANCE.getGateOpen());
                assertEquals(0, Rollers.INSTANCE.getIntakePower(), 0);

                // A new in-range measured pose re-enables feeding even if prediction is closer.
                Shooter.INSTANCE.updateWithMotion(new Pose(65, 10), -70, 0, 0, 200, 0);
                assertTrue(Flywheel.INSTANCE.getDistanceToGoalInches() < 33);
                assertEquals(55, Shooter.INSTANCE.getGateDistanceInches(), 0);
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
                assertTrue(Shooter.INSTANCE.getGateOpen());
                assertTrue(hardware.devices.get("shooter").number("Power") > 0.0);
                assertEquals(previousRumbles + 1, gamepad.rumbleCount);
                gamepad.left_bumper = false;
                Shooter.INSTANCE.updateGateFromGamepad(gamepad);
            }
        } finally {
            Rollers.INSTANCE.stop();
            Shooter.INSTANCE.stop();
            Shooter.INSTANCE.toggleMode(Shooter.Mode.NORMAL);
            Flywheel.AUTO_DISTANCE_SHOT = savedAuto;
            Shooter.INSTANCE.setAutoFlywheel(savedVelocity);
            Shooter.INSTANCE.setAutoHood(savedHood);
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void backupCanShootInsideTheCutoffAndWithoutLocalization() {
        TestHardware hardware = new TestHardware();
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        RecordingGamepad gamepad = new RecordingGamepad();
        Shooter shooter = Shooter.INSTANCE;
        shooter.init(hardware);
        try {
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(10, 10));
            shooter.toggleMode(Shooter.Mode.BACKUP);
            shooter.update(new Pose(20, 10));
            gamepad.left_bumper = true;
            shooter.updateGateFromGamepad(gamepad);
            assertTrue(shooter.getGateOpen());
            assertEquals(0, gamepad.rumbleCount);
            assertTrue(hardware.devices.get("shooter").number("Power") > 0.0);

            shooter.update(new Pose(Double.NaN, 10));
            shooter.updateGateFromGamepad(gamepad);
            assertTrue(shooter.getGateOpen());
            assertEquals(Flywheel.BACKUP_TARGET_VELOCITY_TPS, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            assertTrue(hardware.devices.get("shooter").number("Power") > 0.0);

            shooter.toggleMode(Shooter.Mode.NORMAL);
            shooter.update(new Pose(20, 10));
            shooter.updateGateFromGamepad(gamepad);
            assertFalse(shooter.getGateOpen());
        } finally {
            shooter.stop();
            shooter.toggleMode(Shooter.Mode.NORMAL);
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void turretUsesLiveEncoderFeedbackAndStopsThroughShooterLifecycle() {
        TestHardware hardware = new TestHardware();
        Shooter.INSTANCE.init(hardware);
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        try {
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(0.0, -10.0));
            Device motor = hardware.devices.get("turret");
            Device encoder = hardware.devices.get("frDrive");
            assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.values.get("Mode"));
            assertEquals(0, motor.calls("setTargetPosition"));
            assertEquals(0, encoder.calls("setMode"));
            assertEquals(0, encoder.calls("setPower"));
            // INIT never moves the turret, even if a subsystem update is called.
            Shooter.INSTANCE.update(new Pose(0, 0, 0));
            assertEquals(0, motor.number("Power"), 0);
            Shooter.INSTANCE.start();
            Shooter.INSTANCE.update(new Pose(0, 0, 0));
            assertEquals(90, Turret.INSTANCE.getTargetDegrees(), 1e-9);
            assertEquals(1.0, motor.number("Power"), 0.0);

            // Same target, new encoder reading: output must respond to motion.
            encoder.values.put("CurrentPosition", 428); // approximately 89.05 turret degrees
            encoder.values.put("Velocity", 384.5); // 80 turret degrees/s
            Shooter.INSTANCE.update(new Pose(0, 0, 0));
            assertTrue(motor.number("Power") < 0);
            encoder.values.put("Velocity", 0.0);
            Shooter.INSTANCE.update(new Pose(0, 0, 0));
            assertTrue(motor.number("Power") > 0);
            encoder.values.put("CurrentPosition", 432); // within 0.21 degrees of target
            Shooter.INSTANCE.update(new Pose(0, 0, 0));
            assertEquals(0, motor.number("Power"), 0);

            Shooter.INSTANCE.stop();
            assertEquals(0, motor.number("Power"), 0);
            Turret.INSTANCE.update(new Pose(0, 0, 0));
            assertEquals(0, motor.number("Power"), 0);
            TestHardware nextRun = new TestHardware();
            Shooter.INSTANCE.init(nextRun);
            assertEquals(0, Encoders.INSTANCE.getTrueDegrees(), 0);
            Shooter.INSTANCE.start();
            Shooter.INSTANCE.update(new Pose(0, 0, 0));
            assertEquals(1.0, nextRun.devices.get("turret").number("Power"), 0);
        } finally {
            Shooter.INSTANCE.stop();
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void turretReseedsAtStartAndBlocksOutwardPowerPastMinus180ToPlus180Limits() {
        TestHardware hardware = new TestHardware();
        Turret.INSTANCE.init(hardware);
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        try {
            // Movement during INIT must be included in the starting absolute angle.
            hardware.absoluteVoltage = 3.3 * 45.0 / 360.0;
            Device encoder = hardware.devices.get("frDrive");
            encoder.values.put("CurrentPosition", 1000);
            Turret.INSTANCE.start();
            assertEquals(-10, Encoders.INSTANCE.getTrueDegrees(), 1e-9);

            // Seed at forward for the limit checks, without resetting the encoder input.
            hardware.absoluteVoltage = 0;
            encoder.values.put("CurrentPosition", 0);
            Turret.INSTANCE.start();
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(10, 0));
            Device motor = hardware.devices.get("turret");
            encoder.values.put("CurrentPosition", -1154); // less than -180 degrees
            encoder.values.put("Velocity", 3845.0);
            Turret.INSTANCE.update(new Pose(0, 0, Math.toRadians(140)));
            assertTrue(Encoders.INSTANCE.getTrueDegrees() < -180);
            assertTrue(motor.number("Power") > 0); // returning inside the range is allowed

            // At +181 degrees, a fast negative velocity would otherwise command farther out.
            encoder.values.put("CurrentPosition", 870);
            encoder.values.put("Velocity", -3845.0);
            Turret.INSTANCE.update(new Pose(0, 0, Math.PI));
            assertTrue(Encoders.INSTANCE.getTrueDegrees() > 180);
            assertEquals(0, motor.number("Power"), 0);
            encoder.values.put("Velocity", 0.0);
            Turret.INSTANCE.update(new Pose(0, 0, Math.PI));
            assertTrue(motor.number("Power") < 0); // returning inside the range is allowed
        } finally {
            Turret.INSTANCE.stop();
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void backupCorrectsFiveDegreeAbsoluteErrorAndKeepsDrivingAfterModeToggles()
            throws InterruptedException {
        TestHardware hardware = new TestHardware();
        double voltsPerDegree = TurretConfig.ABSOLUTE_FULL_SCALE_VOLTS / 360.0;
        hardware.absoluteVoltage = TurretConfig.ABSOLUTE_ZERO_DEG * voltsPerDegree;
        Shooter.INSTANCE.init(hardware);
        Shooter.INSTANCE.start();
        Pose pose = new Pose(54.4, 7.3, Math.PI);
        try {
            Shooter.INSTANCE.toggleMode(Shooter.Mode.BACKUP);
            // Two small errors and an isolated spike must leave a stationary turret parked.
            for (double error : new double[]{0.4, 0.4, 5, 0, 5}) {
                hardware.absoluteVoltage = ((TurretConfig.ABSOLUTE_ZERO_DEG + 360
                        - error * TurretConfig.MOTOR_REVS_PER_TURRET_REV) % 360) * voltsPerDegree;
                Thread.sleep(110);
                Shooter.INSTANCE.updateWithMotion(pose, 40, -20, 2, 0, 0, null,
                        org.firstinspires.ftc.teamcode.control.ShotLead.LAMBERT);
                assertFalse(Encoders.INSTANCE.getCalibrationAccepted());
                assertEquals(0, Turret.INSTANCE.getMotorPower(), 0);
                assertEquals(0, Turret.INSTANCE.getTargetRateDegPerSec(), 0);
                assertSame(pose, Shooter.INSTANCE.getPredictedShotPose());
            }
            Shooter.INSTANCE.toggleMode(Shooter.Mode.NORMAL);
            Shooter.INSTANCE.update(pose);
            Shooter.INSTANCE.toggleMode(Shooter.Mode.BACKUP);
            for (int i = 0; i < 2; i++) {
                Thread.sleep(110);
                Shooter.INSTANCE.update(pose);
                assertEquals(i == 1, Encoders.INSTANCE.getCalibrationAccepted());
            }
            assertEquals(5, Encoders.INSTANCE.getTrueDegrees(), 1e-9);
            assertEquals(0, Turret.INSTANCE.getTargetDegrees(), 0);
            assertEquals(-0.20, Turret.INSTANCE.getMotorPower(), 1e-9);
            hardware.devices.get("frDrive").values.put("CurrentPosition", -24);
            hardware.devices.get("frDrive").values.put("Velocity", -240.0);
            Shooter.INSTANCE.update(pose);
            assertTrue(Turret.INSTANCE.getMotorPower() > 0);
            hardware.devices.get("frDrive").values.put("Velocity", 240.0);
            Shooter.INSTANCE.update(pose);
            assertTrue(Turret.INSTANCE.getMotorPower() < 0);
            hardware.devices.get("frDrive").values.put("Velocity", 0.0);
            hardware.absoluteVoltage = TurretConfig.ABSOLUTE_ZERO_DEG * voltsPerDegree;
            Thread.sleep(110);
            Shooter.INSTANCE.update(pose);
            assertEquals(0, Encoders.INSTANCE.getTrueDegrees(), TurretConfig.DEADBAND_DEG);
            assertEquals(0, Turret.INSTANCE.getMotorPower(), 0);
            // Three ticks of drift stay quiet after settling. Five restart correction.
            hardware.devices.get("frDrive").values.put("CurrentPosition", -21);
            Shooter.INSTANCE.update(pose);
            assertEquals(0, Turret.INSTANCE.getMotorPower(), 0);
            hardware.devices.get("frDrive").values.put("CurrentPosition", -19);
            Shooter.INSTANCE.update(pose);
            assertTrue(Turret.INSTANCE.getMotorPower() < 0);
            hardware.devices.get("frDrive").values.put("CurrentPosition", -21);
            Shooter.INSTANCE.update(pose);
            assertTrue(Turret.INSTANCE.getMotorPower() < 0);
        } finally {
            Shooter.INSTANCE.stop();
        }
    }

    @Test
    public void parkingPreservesMultipleEncoderTurnsAndSurvivesShooterUpdatesAndStop() {
        TestHardware hardware = new TestHardware();
        Shooter.INSTANCE.init(hardware);
        Shooter.INSTANCE.start();
        try {
            // Two motor revolutions: the absolute reading is zero again, but the turret is at 160°.
            hardware.devices.get("frDrive").values.put("CurrentPosition", 769);
            Shooter.INSTANCE.setForceTurretZero(true);
            Turret.INSTANCE.parkAtZero();
            assertEquals(160, Encoders.INSTANCE.getTrueDegrees(), 1e-9);
            assertEquals(0, Turret.INSTANCE.getTargetDegrees(), 0);
            assertTrue(hardware.devices.get("turret").number("Power") < 0);

            Shooter.INSTANCE.toggleMode(Shooter.Mode.AUTO);
            Shooter.INSTANCE.update(new Pose(54.4, 7.3, Math.PI));
            Shooter.INSTANCE.update(new Pose(64, 127, Math.PI / 2));
            assertEquals(0, Turret.INSTANCE.getTargetDegrees(), 0);
            assertTrue(hardware.devices.get("turret").number("Power") < 0);

            // The route can finish before or after the parking deadline.
            Shooter.INSTANCE.stop();
            Turret.INSTANCE.parkAtZero();
            assertEquals(160, Encoders.INSTANCE.getTrueDegrees(), 1e-9);
            assertTrue(hardware.devices.get("turret").number("Power") < 0);
        } finally {
            Shooter.INSTANCE.stop();
            Shooter.INSTANCE.setForceTurretZero(false);
        }
    }

    @Test
    public void teleOpRestoresAutoTurretRevolutionAndTracksMovementBeforeStart() {
        TestHardware hardware = new TestHardware();
        Device encoder = hardware.devices.get("frDrive");
        Turret turret = Turret.INSTANCE;
        Shooter shooter = Shooter.INSTANCE;
        Encoders encoders = Encoders.INSTANCE;
        hardware.absoluteVoltage =
                TurretConfig.ABSOLUTE_ZERO_DEG * TurretConfig.ABSOLUTE_FULL_SCALE_VOLTS / 360.0;
        encoder.values.put("CurrentPosition", 500);
        shooter.init(hardware);
        shooter.start();
        try {
            // The turret moves two motor revolutions after the last Auto update.
            encoder.values.put("CurrentPosition", 1269);
            shooter.stop();
            Encoders.Position endOfAuto = encoders.capturePosition();
            assertNotNull(endOfAuto);
            assertEquals(1269, endOfAuto.getTicks());
            assertEquals(160, endOfAuto.getDegrees(), 1e-9);

            double degreesPerTick = 360.0
                    / (TurretConfig.TICKS_PER_MOTOR_REV * TurretConfig.MOTOR_REVS_PER_TURRET_REV);
            encoder.values.put("CurrentPosition", 1169);
            turret.init(hardware, endOfAuto);
            assertEquals(160 - 100 * degreesPerTick, encoders.getTrueDegrees(), 1e-9);
            assertEquals(0, hardware.devices.get("turret").number("Power"), 0);

            encoder.values.put("CurrentPosition", 1369);
            shooter.init(hardware, false);
            shooter.start();
            assertEquals(160 + 100 * degreesPerTick, encoders.getTrueDegrees(), 1e-9);
            assertEquals(encoders.getTrueDegrees(), turret.getTargetDegrees(), 1e-9);
            assertEquals(0, encoder.calls("setMode"));

            turret.init(hardware);
            assertEquals(0, encoders.getTrueDegrees(), 1e-9);
        } finally {
            shooter.stop();
        }
    }

    @Test
    public void flywheelSkipsIdenticalCommandsWithoutDroppingSmallPowerCorrections() {
        boolean savedAuto = Flywheel.AUTO_DISTANCE_SHOT;
        double savedTarget = Flywheel.TARGET_VELOCITY_TPS;
        double savedHood = Flywheel.HOOD_POSITION;
        TestHardware hardware = new TestHardware();
        try {
            Flywheel.AUTO_DISTANCE_SHOT = false;
            Flywheel.TARGET_VELOCITY_TPS = 1500;
            Flywheel.HOOD_POSITION = ServoPositions.HOOD_DEFAULT;
            Flywheel.INSTANCE.init(hardware);
            Device motor = hardware.devices.get("shooter");
            Device hood = hardware.devices.get("hood");
            Flywheel.INSTANCE.update(new Pose(0, 0), 1500);
            int motorWrites = motor.calls("setPower");
            int hoodWrites = hood.calls("setPosition");
            Flywheel.INSTANCE.update(new Pose(0, 0), 1500);
            assertEquals(motorWrites, motor.calls("setPower"));
            assertEquals(hoodWrites, hood.calls("setPosition"));

            Flywheel.HOOD_POSITION = ServoPositions.HOOD_DEFAULT + 0.0005;
            Flywheel.INSTANCE.update(new Pose(0, 0), 1499.999);
            assertEquals(motorWrites + 1, motor.calls("setPower"));
            double feedforward = Flywheel.KS + Flywheel.KV * 1500;
            assertEquals(feedforward + Flywheel.KP * 0.001, motor.number("Power"), 1e-12);
            assertEquals(hoodWrites, hood.calls("setPosition"));
            Flywheel.HOOD_POSITION = ServoPositions.HOOD_DEFAULT + 0.0012;
            Flywheel.INSTANCE.update(new Pose(0, 0), 1499.999);
            assertEquals(Flywheel.HOOD_POSITION, hood.number("Position"), 1e-12);
            Flywheel.INSTANCE.stop();
            assertEquals(0, motor.number("Power"), 0);

            // Reinitializing must bind and command fresh hardware, regardless of cached values.
            TestHardware nextRun = new TestHardware();
            Flywheel.INSTANCE.init(nextRun);
            Flywheel.INSTANCE.update(new Pose(0, 0), 1500);
            assertEquals(feedforward, nextRun.devices.get("shooter").number("Power"), 1e-12);
        } finally {
            Flywheel.INSTANCE.stop();
            Flywheel.AUTO_DISTANCE_SHOT = savedAuto;
            Flywheel.TARGET_VELOCITY_TPS = savedTarget;
            Flywheel.HOOD_POSITION = savedHood;
        }
    }

    @Test
    public void flywheelUsesMeasuredVelocityAndCommandsBoundedPower() {
        boolean savedAuto = Flywheel.AUTO_DISTANCE_SHOT;
        double savedTarget = Flywheel.TARGET_VELOCITY_TPS;
        Flywheel.AUTO_DISTANCE_SHOT = false;
        Flywheel.TARGET_VELOCITY_TPS = 1500;
        TestHardware hardware = new TestHardware();
        Flywheel.INSTANCE.init(hardware);
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        try {
            CurrAlliance.INSTANCE.setCurrGoal(new Pose(70.0, 0.0));
            Device motor = hardware.devices.get("shooter");
            motor.values.put("Velocity", 1500.0);
            Flywheel.INSTANCE.update(new Pose(0.0, 0.0));
            assertEquals(1500.0, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            assertEquals(Flywheel.KV * 1500.0 + Flywheel.KS, motor.number("Power"), 1e-9);
            motor.values.put("Velocity", 0.0);
            Flywheel.INSTANCE.update(new Pose(0.0, 0.0));
            assertEquals(1.0, motor.number("Power"), 0.0);
            motor.values.put("Velocity", 2000.0);
            Flywheel.INSTANCE.update(new Pose(0.0, 0.0));
            assertEquals(0.0, motor.number("Power"), 0.0);
            Flywheel.INSTANCE.stop();
            assertEquals(0.0, motor.number("Power"), 0.0);
        } finally {
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
            Flywheel.AUTO_DISTANCE_SHOT = savedAuto;
            Flywheel.TARGET_VELOCITY_TPS = savedTarget;
        }
    }

    @Test
    public void autoShooterUsesLiveGainsWithoutReinitializingHardware() {
        double savedKP = Flywheel.KP;
        double savedKS = Flywheel.KS;
        double savedKV = Flywheel.KV;
        boolean savedVoltageCompensation = Flywheel.VOLTAGE_COMPENSATION_ENABLED;
        TestHardware hardware = new TestHardware();
        try {
            Flywheel.VOLTAGE_COMPENSATION_ENABLED = false;
            Flywheel.KP = 0.001;
            Flywheel.KS = 0.04;
            Flywheel.KV = 0.00038;
            Flywheel.INSTANCE.init(hardware);
            Device motor = hardware.devices.get("shooter");
            Pose pose = new Pose(0, 0);
            Flywheel.INSTANCE.updateAuto(pose, 900, 1000, ServoPositions.HOOD_DEFAULT);
            assertEquals(0.52, motor.number("Power"), 1e-12);

            Flywheel.KP = 0.002;
            Flywheel.INSTANCE.updateAuto(pose, 900, 1000, ServoPositions.HOOD_DEFAULT);
            assertEquals(0.62, motor.number("Power"), 1e-12);
            Flywheel.KS = 0.08;
            Flywheel.INSTANCE.updateAuto(pose, 900, 1000, ServoPositions.HOOD_DEFAULT);
            assertEquals(0.66, motor.number("Power"), 1e-12);
            Flywheel.KV = 0.0004;
            Flywheel.INSTANCE.updateAuto(pose, 900, 1000, ServoPositions.HOOD_DEFAULT);
            assertEquals(0.68, motor.number("Power"), 1e-12);
            Flywheel.INSTANCE.updateAuto(pose, 2000, 1000, ServoPositions.HOOD_DEFAULT);
            assertEquals(-1.0, motor.number("Power"), 0.0);

            Flywheel.KP = Double.NaN;
            Flywheel.INSTANCE.updateAuto(pose, 900, 1000, ServoPositions.HOOD_DEFAULT);
            assertEquals(0, motor.number("Power"), 0);
        } finally {
            Flywheel.INSTANCE.stop();
            Flywheel.KP = savedKP;
            Flywheel.KS = savedKS;
            Flywheel.KV = savedKV;
            Flywheel.VOLTAGE_COMPENSATION_ENABLED = savedVoltageCompensation;
        }
    }

    @Test
    public void flywheelUsesLiveDashboardTargetWithoutResettingItAtInit() {
        boolean savedAuto = Flywheel.AUTO_DISTANCE_SHOT;
        Flywheel.AUTO_DISTANCE_SHOT = false;
        double savedTarget = Flywheel.TARGET_VELOCITY_TPS;
        TestHardware hardware = new TestHardware();
        try {
            Flywheel.TARGET_VELOCITY_TPS = 1800;
            Flywheel.INSTANCE.init(hardware);
            Device motor = hardware.devices.get("shooter");
            assertEquals(1800, Flywheel.TARGET_VELOCITY_TPS, 0);
            motor.values.put("Velocity", 1540.0);
            Flywheel.INSTANCE.update(new Pose(0, 0));
            assertEquals(1540, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            assertEquals(Flywheel.KV * 1540 + Flywheel.KS, motor.number("Power"), 1e-9);

            Flywheel.TARGET_VELOCITY_TPS = 1200;
            motor.values.put("Velocity", 1200.0);
            Flywheel.INSTANCE.update(new Pose(0, 0));
            assertEquals(1200, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            assertEquals(Flywheel.KV * 1200 + Flywheel.KS, motor.number("Power"), 1e-9);

            Flywheel.TARGET_VELOCITY_TPS = 0;
            Flywheel.INSTANCE.update(new Pose(0, 0));
            assertEquals(0, motor.number("Power"), 0);
        } finally {
            Flywheel.INSTANCE.stop();
            Flywheel.TARGET_VELOCITY_TPS = savedTarget;
            Flywheel.AUTO_DISTANCE_SHOT = savedAuto;
        }
    }

    @Test
    public void automaticShotTracksSelectedGoalAndSupportsManualDashboardOverride() {
        boolean savedAuto = Flywheel.AUTO_DISTANCE_SHOT;
        double savedTarget = Flywheel.TARGET_VELOCITY_TPS;
        double savedHood = Flywheel.HOOD_POSITION;
        org.firstinspires.ftc.teamcode.Util.Alliance savedAlliance = CurrAlliance.INSTANCE.getCur();
        boolean savedUseGoal1 = CurrAlliance.INSTANCE.getUseGoal1();
        Pose savedGoal = CurrAlliance.INSTANCE.getCurrGoal();
        TestHardware hardware = new TestHardware();
        try {
            Flywheel.AUTO_DISTANCE_SHOT = true;
            Flywheel.HOOD_POSITION = ServoPositions.HOOD_DEFAULT;
            Flywheel.INSTANCE.init(hardware);
            CurrAlliance.INSTANCE.setCur(new org.firstinspires.ftc.teamcode.Util.Alliance(0, 0, 87, 0));
            CurrAlliance.INSTANCE.SwitchGoal(1);
            Pose pose = new Pose(40, 0, 1.0);
            Flywheel.INSTANCE.update(pose, 1440);
            assertEquals(1360, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            assertEquals(0.29, hardware.devices.get("hood").number("Position"), 1e-12);
            Flywheel.INSTANCE.update(new Pose(pose.x(), pose.y(), -2.0), 1440);
            assertEquals(1360, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);

            CurrAlliance.INSTANCE.ToggleGoal();
            Flywheel.INSTANCE.update(pose, 1440);
            assertEquals(87 - pose.x(), Flywheel.INSTANCE.getDistanceToGoalInches(), 1e-9);
            assertEquals(1380, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            assertEquals(0.255, Flywheel.INSTANCE.getHoodPosition(), 1e-12);
            Flywheel.INSTANCE.update(new Pose(-200, 0), 1440);
            assertEquals(1740, Flywheel.INSTANCE.getFlyWheelVelo(), 1e-9);
            assertTrue(Flywheel.INSTANCE.getShotClamped());

            Flywheel.AUTO_DISTANCE_SHOT = false;
            Flywheel.TARGET_VELOCITY_TPS = 1700;
            Flywheel.HOOD_POSITION = 1.0;
            Flywheel.INSTANCE.update(pose, 1700);
            assertEquals(1540, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            assertEquals(ServoPositions.HOOD_MAX, hardware.devices.get("hood").number("Position"), 1e-12);
            Flywheel.AUTO_DISTANCE_SHOT = true;
            Flywheel.INSTANCE.update(new Pose(Double.NaN, 0), 1700);
            assertEquals(0, Flywheel.INSTANCE.getFlyWheelVelo(), 0);
            assertEquals(0, hardware.devices.get("shooter").number("Power"), 0);
            assertEquals(ServoPositions.HOOD_MAX, hardware.devices.get("hood").number("Position"), 1e-12);
        } finally {
            Flywheel.INSTANCE.stop();
            Flywheel.AUTO_DISTANCE_SHOT = savedAuto;
            Flywheel.TARGET_VELOCITY_TPS = savedTarget;
            Flywheel.HOOD_POSITION = savedHood;
            CurrAlliance.INSTANCE.setCur(savedAlliance);
            CurrAlliance.INSTANCE.SwitchGoal(savedUseGoal1 ? 1 : 2);
            CurrAlliance.INSTANCE.setCurrGoal(savedGoal);
        }
    }

    @Test
    public void shooterRebindsHardwareAndClosesGateWhenStopped() {
        TestHardware hardware = new TestHardware();
        Shooter.INSTANCE.init(hardware);
        assertEquals(0.87, hardware.devices.get("gate").number("Position"), 0.0);
        assertEquals(ServoPositions.HOOD_DEFAULT, hardware.devices.get("hood").number("Position"), 0.0);
        Shooter.INSTANCE.update(new Pose(0, 0));
        Shooter.INSTANCE.setGate(true);
        assertTrue(Shooter.INSTANCE.getGateOpen());
        assertEquals(0.75, hardware.devices.get("gate").number("Position"), 0.0);
        Shooter.INSTANCE.stop();
        assertFalse(Shooter.INSTANCE.getGateOpen());
        assertEquals(0.87, hardware.devices.get("gate").number("Position"), 0.0);
        assertEquals(0.0, hardware.devices.get("shooter").number("Power"), 0.0);

        TestHardware nextRun = new TestHardware();
        Shooter.INSTANCE.init(nextRun);
        Shooter.INSTANCE.update(new Pose(0, 0));
        Shooter.INSTANCE.setGate(true);
        assertEquals(0.75, nextRun.devices.get("gate").number("Position"), 0.0);
        assertEquals(0.87, hardware.devices.get("gate").number("Position"), 0.0);
        Shooter.INSTANCE.stop();
    }

    @Test
    public void shootingGateFollowsButtonStateWithoutRepeatedWrites() {
        TestHardware hardware = new TestHardware();
        Shooter.INSTANCE.init(hardware);
        try {
            Device gate = hardware.devices.get("gate");
            Shooter.INSTANCE.update(new Pose(0, 0));
            Shooter.INSTANCE.setGate(true);
            assertTrue(Shooter.INSTANCE.getGateOpen());
            assertEquals(0.75, gate.number("Position"), 0.0);
            int writes = gate.calls("setPosition");
            for (int i = 0; i < 100; i++) {
                Shooter.INSTANCE.setGate(true);
            }
            assertTrue(Shooter.INSTANCE.getGateOpen());
            assertEquals(0.75, gate.number("Position"), 0.0);
            assertEquals(writes, gate.calls("setPosition"));

            Shooter.INSTANCE.setGate(false);
            assertFalse(Shooter.INSTANCE.getGateOpen());
            assertEquals(0.87, gate.number("Position"), 0.0);
            Shooter.INSTANCE.setGate(false);
            assertEquals(writes + 1, gate.calls("setPosition"));
            Shooter.INSTANCE.setGate(true);
            assertEquals(0.75, gate.number("Position"), 0.0);
        } finally {
            Shooter.INSTANCE.stop();
        }
    }

    @Test
    public void flowersStartUpAndToggleOncePerBumperPress() {
        TestHardware hardware = new TestHardware();
        Flowers.INSTANCE.init(hardware);
        Device left = hardware.devices.get("left_flower");
        Device right = hardware.devices.get("right_flower");
        assertFalse(Flowers.INSTANCE.isDown());
        assertEquals(0.83, left.number("Position"), 0.0);
        assertTrue(right.callCounts.isEmpty());

        Flowers.INSTANCE.updateToggle(true);
        assertTrue(Flowers.INSTANCE.isDown());
        assertEquals(0.5, left.number("Position"), 0.0);
        int leftWrites = left.calls("setPosition");
        Flowers.INSTANCE.updateToggle(true);
        Flowers.INSTANCE.updateToggle(true);
        Flowers.INSTANCE.updateToggle(false);
        assertTrue(Flowers.INSTANCE.isDown());
        assertEquals(leftWrites, left.calls("setPosition"));
        assertTrue(right.callCounts.isEmpty());

        Flowers.INSTANCE.updateToggle(true);
        assertFalse(Flowers.INSTANCE.isDown());
        assertEquals(0.83, left.number("Position"), 0.0);
        Flowers.INSTANCE.updateToggle(true);
        assertFalse(Flowers.INSTANCE.isDown());
        assertTrue(right.callCounts.isEmpty());
    }

    @Test
    public void flowersReinitializeUpWithFreshButtonState() {
        TestHardware hardware = new TestHardware();
        hardware.devices.remove("right_flower");
        Flowers.INSTANCE.init(hardware);
        Flowers.INSTANCE.updateToggle(true);
        TestHardware nextRun = new TestHardware();
        nextRun.devices.remove("right_flower");
        Flowers.INSTANCE.init(nextRun);
        assertFalse(Flowers.INSTANCE.isDown());
        assertEquals(0.83, nextRun.devices.get("left_flower").number("Position"), 0.0);
        Flowers.INSTANCE.updateToggle(true);
        assertTrue(Flowers.INSTANCE.isDown());
        assertEquals(0.5, nextRun.devices.get("left_flower").number("Position"), 0.0);
    }

    @Test
    public void combinedCurrentTripsForwardPowerAndLeavesReverseAvailable() {
        TestHardware hardware = new TestHardware();
        Rollers rollers = Rollers.INSTANCE;
        RecordingGamepad gamepad = new RecordingGamepad();
        rollers.init(hardware);
        Device left = hardware.devices.get("left_intake");
        Device right = hardware.devices.get("right_intake");
        try {
            assertEquals(10, left.number("CurrentAlert"), 0);
            assertEquals(10, right.number("CurrentAlert"), 0);
            left.values.put("Current", 6.0);
            right.values.put("Current", 4.0);
            gamepad.right_trigger = 1;
            rollers.update(gamepad, false);
            assertEquals(0, gamepad.rumbleCount);
            assertEquals(Rollers.INTAKE_POWER, left.number("Power"), 0);
            assertEquals(Rollers.INTAKE_POWER, right.number("Power"), 0);

            right.values.put("Current", 4.1);
            rollers.update(gamepad, false);
            assertEquals(1, gamepad.rumbleCount);
            assertEquals(100, gamepad.rumbleDuration);
            assertTrue(rollers.getIntakeCurrentLimitTripped());
            assertEquals(0, left.number("Power"), 0);
            assertEquals(0, right.number("Power"), 0);
            right.values.put("Current", 3.0);
            rollers.update(gamepad, false);
            assertEquals(1, gamepad.rumbleCount);
            assertEquals(0, left.number("Power"), 0);

            gamepad.right_trigger = 0;
            rollers.update(gamepad, false);
            gamepad.right_trigger = 1;
            rollers.update(gamepad, false);
            assertFalse(rollers.getIntakeCurrentLimitTripped());
            assertEquals(Rollers.INTAKE_POWER, left.number("Power"), 0);
            right.values.put("OverCurrent", true);
            rollers.update(gamepad, false);
            assertEquals(2, gamepad.rumbleCount);
            assertTrue(rollers.getIntakeCurrentLimitTripped());
            assertEquals(0, right.number("Power"), 0);

            int currentReads = right.calls("getCurrent");
            int alertReads = right.calls("isOverCurrent");
            gamepad.left_trigger = 1;
            rollers.update(gamepad, false);
            assertEquals(2, gamepad.rumbleCount);
            assertEquals(Rollers.REVERSE_VELOCITY_TPS, right.number("Velocity"), 0);
            rollers.setPower(-0.5);
            assertEquals(-0.5, left.number("Power"), 0);
            assertEquals(-0.5, right.number("Power"), 0);
            assertEquals(currentReads, right.calls("getCurrent"));
            assertEquals(alertReads, right.calls("isOverCurrent"));

            gamepad.right_trigger = 0;
            gamepad.left_trigger = 0;
            rollers.update(gamepad, true);
            assertEquals(3, gamepad.rumbleCount);
            assertTrue(rollers.getIntakeCurrentLimitTripped());
            assertEquals(0, left.number("Power"), 0);
            assertEquals(0, right.number("Power"), 0);
            rollers.update(0, 0, false);
            right.values.put("OverCurrent", false);
            rollers.update(0, 0, true);
            assertEquals(Rollers.SHOOTING_POWER, right.number("Power"), 0);
        } finally {
            rollers.stop();
        }
    }

    private static final class RecordingGamepad extends Gamepad {
        int rumbleCount;
        int rumbleDuration;

        @Override public void rumble(int duration) {
            rumbleCount++;
            rumbleDuration = duration;
        }
    }

    // The SDK interfaces let these tests record hardware commands without Android or a robot.
    private static final class Device {
        final Map<String, Object> values = new HashMap<>();
        final Map<String, Integer> callCounts = new HashMap<>();
        final Object proxy;

        Device(Class<?> type) {
            if (type == DcMotorEx.class) {
                values.put("CurrentPosition", 0);
                values.put("Velocity", 0.0);
                values.put("Current", 0.0);
                values.put("OverCurrent", false);
            }
            proxy = Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (instance, method, args) -> {
                String name = method.getName();
                callCounts.merge(name, 1, Integer::sum);
                if (name.equals("setCurrentAlert")) {
                    values.put("CurrentAlert", args[0]);
                    return null;
                }
                if (name.equals("isOverCurrent")) return values.get("OverCurrent");
                if (name.startsWith("set") && args.length == 1) {
                    values.put(name.substring(3), args[0]);
                    return null;
                }
                if (name.startsWith("get") && values.containsKey(name.substring(3))) {
                    return values.get(name.substring(3));
                }
                throw new UnsupportedOperationException(name);
            });
        }

        double number(String property) {
            return ((Number) values.get(property)).doubleValue();
        }

        int calls(String method) {
            return callCounts.getOrDefault(method, 0);
        }
    }

    private static final class TestHardware extends HardwareMap {
        final Map<String, Device> devices = new HashMap<>();
        double absoluteVoltage = 0;
        final AnalogInput absoluteEncoder = new AnalogInput(null, 0) {
            @Override public double getVoltage() { return absoluteVoltage; }
        };

        TestHardware() {
            super(null, null);
            for (String name : new String[]{"flDrive", "frDrive", "blDrive", "brDrive", "left_intake", "right_intake", "shooter", "turret"}) {
                devices.put(name, new Device(DcMotorEx.class));
            }
            devices.put("gate", new Device(Servo.class));
            devices.put("hood", new Device(Servo.class));
            devices.put("left_flower", new Device(Servo.class));
            devices.put("right_flower", new Device(Servo.class));
        }

        @Override
        public <T> T get(Class<? extends T> type, String name) {
            if (type == AnalogInput.class && name.equals("absEn")) return type.cast(absoluteEncoder);
            return type.cast(devices.get(name).proxy);
        }
    }
}

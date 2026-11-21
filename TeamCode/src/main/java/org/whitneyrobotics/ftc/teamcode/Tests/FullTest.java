package org.whitneyrobotics.ftc.teamcode.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.whitneyrobotics.ftc.teamcode.Extensions.OpModeEx.OpModeEx;
import org.whitneyrobotics.ftc.teamcode.Extensions.TelemetryPro.LineItem.Color;
import org.whitneyrobotics.ftc.teamcode.Extensions.TelemetryPro.LineItem.RichTextFormat;
import org.whitneyrobotics.ftc.teamcode.pedro.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@Config
@TeleOp(name = "fulltest", group = "Tests")
public class FullTest extends OpModeEx {
    public static volatile double OUTTAKE_KP = 25;
    public static volatile double OUTTAKE_KI = 0.3;
    public static volatile double OUTTAKE_KD = 0;
    public static volatile double OUTTAKE_KF = 18;

    private static final double OUTTAKE_TICKS_PER_REV = 28;
    private static final int OUTTAKE_START_RPM = 3300;
    private static final int OUTTAKE_RPM_STEP = 100;

    private static final int INTAKE_START_RPM = 2000;
    private static final int INTAKE_RPM_STEP = 50;

    private static final double READY_ERROR_RPM = 100;
    private static final double READY_WINDOW_SECONDS = 1;
    private static final int READY_RUMBLE_MS = 500;

    private static final double DASHBOARD_SAMPLE_SECONDS = 0.05;

    private Follower follower;
    private IMU imu;
    private double startingHeading;
    private boolean fieldCentric;

    private DcMotorEx outtakeMotor;
    private DcMotorEx intakeMotor;
    private Servo outtakeServo;
    private int outtakeRpm = OUTTAKE_START_RPM;
    private int intakeRpm = INTAKE_START_RPM;
    private double intakeTicks;
    private boolean outtakeOn, intakeOn, gateExtended;
    private PIDFCoefficients originalOuttakePid;

    private boolean rightTriggerPressed;

    private double errorSum, errorSeconds, lastErrorTime = Double.NaN;
    private int lastTargetRpm;
    private boolean outtakeReady;

    private VoltageSensor battery;
    private double nextDashboardSample;
    private PIDFCoefficients outtakePid, intakePid;
    private double nextElectricalSample;
    private double voltage = Double.NaN, outtakeAmps = Double.NaN, intakeAmps = Double.NaN;

    private BufferedWriter log;
    private String logStatus = "Not started";
    private double nextSample, nextFlush = 1;

    @Override
    public void initInternal() {
        initDrivetrain();
        initMechanisms();

        if (hardwareMap.voltageSensor.iterator().hasNext()) battery = hardwareMap.voltageSensor.iterator().next();
        try { intakePid = intakeMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER); } catch (RuntimeException ignored) { }
    }

    private void initDrivetrain() {
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        startingHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        Localizer headingOnly = new Localizer() {
            private MotionState state = MotionState.zero();
            private double headingOffset;

            @Override
            public void setPose(Pose pose) {
                headingOffset = pose.heading() - imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                state = MotionState.zero().withPose(pose);
            }

            @Override
            public MotionState state() {
                return state;
            }

            @Override
            public void update() {
                Pose pose = state.pose();
                state = MotionState.zero().withPose(new Pose(pose.x(), pose.y(),
                        imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS) + headingOffset));
            }

            @Override
            public void reset() {
                setPose(Pose.zero());
            }
        };
        follower = new Follower(headingOnly, Constants.drivetrain(hardwareMap), Constants.foresight());
        follower.setPose(Pose.zero());
        follower.update();
        for (String name : new String[]{"fL", "bL", "fR", "bR"}) {
            hardwareMap.get(DcMotorEx.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    private void initMechanisms() {
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        outtakeServo = hardwareMap.get(Servo.class, "outtakeServo");
        outtakeServo.setPosition(0);
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeTicks = intakeMotor.getMotorType().getTicksPerRev();
        if (intakeTicks <= 0) throw new IllegalStateException("Configure the intake motor encoder type");
        originalOuttakePid = outtakeMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakePid = originalOuttakePid;
        applyOuttakePidf();
    }

    @Override
    public void startInternal() {
        configureGamepadControls();
        startLog();
    }

    private void configureGamepadControls() {
        gamepad1.BUMPER_RIGHT.onPress(() -> fieldCentric = !fieldCentric);

        gamepad1.TRIANGLE.onPress(() -> outtakeOn = !outtakeOn);
        gamepad1.SQUARE.onPress(() -> outtakeRpm = Math.max(0, outtakeRpm - OUTTAKE_RPM_STEP));
        gamepad1.CIRCLE.onPress(() -> outtakeRpm += OUTTAKE_RPM_STEP);

        gamepad1.DPAD_UP.onPress(() -> intakeOn = true);
        gamepad1.DPAD_DOWN.onPress(() -> intakeOn = false);
        gamepad1.DPAD_LEFT.onPress(() -> intakeRpm = Math.max(0, intakeRpm - INTAKE_RPM_STEP));
        gamepad1.DPAD_RIGHT.onPress(() -> intakeRpm += INTAKE_RPM_STEP);
    }

    private void updateRightTrigger() {
        boolean pressed = gamepad1.RIGHT_TRIGGER.value() > 0.5;
        if (pressed && !rightTriggerPressed) {
            toggleGate();
        }
        rightTriggerPressed = pressed;
    }

    private void toggleGate() {
        gateExtended = !gateExtended;
        outtakeServo.setPosition(gateExtended ? 1 : 0);
    }

    @Override
    protected void loopInternal() {
        updateRightTrigger();

        double forward = gamepad1.LEFT_STICK_Y.value();
        double lateral = -gamepad1.LEFT_STICK_X.value();
        double turn = -gamepad1.RIGHT_STICK_X.value();
        double speed = gamepad1.BUMPER_LEFT.value() ? 0.5 : 1.0;
        forward = forward * forward * forward * speed;
        lateral = lateral * lateral * lateral * speed;
        turn = turn * turn * turn * speed;

        if (fieldCentric) {
            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS) - startingHeading;
            follower.manual(ManualDrive.fieldCentric(forward, lateral, turn, heading));
        } else {
            follower.manual(forward, lateral, turn);
        }
        follower.update();

        boolean outtakeReversed = gamepad1.CROSS.value();
        int outtakeTarget = outtakeReversed ? -outtakeRpm : outtakeRpm;
        double outtakeCommand = outtakeOn ? outtakeTarget * OUTTAKE_TICKS_PER_REV / 60 : 0;
        applyOuttakePidf();
        double outtakeRaw = outtakeMotor.getVelocity();
        double outtakeActual = outtakeRaw * 60 / OUTTAKE_TICKS_PER_REV;
        if (outtakeCommand != 0) {
            outtakeMotor.setVelocity(outtakeCommand);
        } else {
            outtakeMotor.setPower(0);
        }

        if (intakeOn && intakeRpm > 0) intakeMotor.setVelocity(intakeRpm * intakeTicks / 60);
        else intakeMotor.setPower(0);

        double intakeRaw = intakeMotor.getVelocity();
        double intakeActual = intakeRaw * 60 / intakeTicks;
        double time = getRuntime();
        updateOuttakeReady(time, outtakeTarget, outtakeActual);

        if (time >= nextDashboardSample) {
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Target RPM", outtakeOn ? outtakeTarget : 0);
            packet.put("Actual RPM", outtakeActual);
            packet.put("Target ticks per second", outtakeCommand);
            packet.put("Actual ticks per second", outtakeRaw);
            packet.put("Outtake PID Active", outtakeOn && outtakeTarget != 0 ? 1 : 0);
            packet.put("Intake Target RPM", intakeOn ? intakeRpm : 0);
            packet.put("Intake Actual RPM", intakeActual);
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
            nextDashboardSample = time + DASHBOARD_SAMPLE_SECONDS;
        }

        if (time >= nextElectricalSample) {
            try { voltage = battery == null ? Double.NaN : battery.getVoltage(); } catch (RuntimeException e) { voltage = Double.NaN; }
            try { outtakeAmps = outtakeMotor.getCurrent(CurrentUnit.AMPS); } catch (RuntimeException e) { outtakeAmps = Double.NaN; }
            try { intakeAmps = intakeMotor.getCurrent(CurrentUnit.AMPS); } catch (RuntimeException e) { intakeAmps = Double.NaN; }
            nextElectricalSample = time + 0.2;
        }

        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (log != null && time >= nextSample) {
            try {
                log.write(time + "," + voltage + "," + (fieldCentric ? "field" : "robot") + "," + yaw + "," + startingHeading + "," + gamepad1.LEFT_STICK_X.value() + "," + gamepad1.LEFT_STICK_Y.value() + "," + gamepad1.RIGHT_STICK_X.value() + "," + gamepad1.BUMPER_LEFT.value() + "," + gamepad1.RIGHT_TRIGGER.value()
                        + motorRow(outtakeMotor, outtakeOn, outtakeTarget, OUTTAKE_TICKS_PER_REV, outtakeRaw, outtakeActual, outtakeAmps, outtakePid)
                        + motorRow(intakeMotor, intakeOn, intakeRpm, intakeTicks, intakeRaw, intakeActual, intakeAmps, intakePid) + "\n");
                nextSample = time + 0.05;
                if (time >= nextFlush) { log.flush(); nextFlush = time + 1; }
            } catch (IOException e) {
                logStatus = "Log error: " + e.getMessage();
                closeLog();
            }
        }

        showDriverStatus(outtakeTarget, outtakeReversed);
        telemetryPro.addData("Outtake RPM", Math.round(outtakeActual) + " / " + (outtakeOn ? outtakeTarget : 0));
        telemetryPro.addData("Intake", (intakeOn ? "On" : "Off") + " target " + intakeRpm + " RPM, actual " + Math.round(intakeActual));
        telemetryPro.addData("Battery volts", voltage);

        telemetryPro.addLine("DIAGNOSTICS", Color.SILVER, RichTextFormat.BOLD);
        telemetryPro.addData("Pedro mode", follower.mode());
        telemetryPro.addData("IMU heading", follower.pose().heading());
        telemetryPro.addData("Outtake encoder", outtakeRaw + " ticks/s; " + OUTTAKE_TICKS_PER_REV + " ticks/rev; " + outtakeMotor.getCurrentPosition() + " ticks");
        telemetryPro.addData("Intake encoder", intakeRaw + " ticks/s; " + intakeTicks + " ticks/rev; " + intakeMotor.getCurrentPosition() + " ticks");
        telemetryPro.addData("Motor current (A)", "Outtake " + outtakeAmps + "; intake " + intakeAmps);
        telemetryPro.addData("Motor types", outtakeMotor.getMotorType().getName() + " / " + intakeMotor.getMotorType().getName());
        telemetryPro.addData("Velocity PIDF", String.valueOf(outtakePid) + " / " + String.valueOf(intakePid));
        telemetryPro.addData("Log", logStatus);
    }

    private void showDriverStatus(int targetRpm, boolean outtakeReversed) {
        boolean active = outtakeOn && targetRpm != 0;
        String flywheelState = "OFF";
        Color flywheelColor = Color.SILVER;
        if (active) {
            flywheelState = outtakeReady ? "READY" : "SETTLING";
            flywheelColor = outtakeReady ? Color.LIME : Color.YELLOW;
        }

        String driveMode = fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC";
        if (gamepad1.BUMPER_LEFT.value()) driveMode += " / SLOW";

        telemetryPro.addLine("DRIVER STATUS", RichTextFormat.BOLD);
        telemetryPro.addData("Flywheel", flywheelState, flywheelColor, RichTextFormat.BOLD);
        telemetryPro.addData("Direction", outtakeReversed ? "REVERSE" : "FORWARD",
                outtakeReversed ? Color.FUCHSIA : Color.AQUA, RichTextFormat.BOLD);
        telemetryPro.addData("Gate", gateExtended ? "EXTENDED" : "RETRACTED",
                gateExtended ? Color.YELLOW : Color.SILVER, RichTextFormat.BOLD);
        telemetryPro.addData("Drive", driveMode, fieldCentric ? Color.AQUA : Color.WHITE, RichTextFormat.BOLD);
    }

    private void applyOuttakePidf() {
        double p = OUTTAKE_KP, i = OUTTAKE_KI, d = OUTTAKE_KD, f = OUTTAKE_KF;
        if (!validGain(p) || !validGain(i) || !validGain(d) || !validGain(f)) {
            telemetryPro.addData("Outtake PIDF", "Invalid gain. Keeping the last applied values.");
            return;
        }
        if (p == outtakePid.p && i == outtakePid.i && d == outtakePid.d && f == outtakePid.f) return;

        PIDFCoefficients gains = new PIDFCoefficients(p, i, d, f);
        outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, gains);
        outtakePid = gains;
    }

    private boolean validGain(double gain) {
        return gain >= 0 && gain <= 32767;
    }

    private void updateOuttakeReady(double time, int targetRpm, double actualRpm) {
        if (!outtakeOn || targetRpm == 0 || !Double.isFinite(actualRpm)
                || targetRpm != lastTargetRpm) {
            errorSum = errorSeconds = 0;
            lastErrorTime = Double.NaN;
            outtakeReady = false;
            lastTargetRpm = targetRpm;
            return;
        }
        if (Double.isFinite(lastErrorTime)) {
            double elapsed = time - lastErrorTime;
            errorSum += Math.abs(targetRpm - actualRpm) * elapsed;
            errorSeconds += elapsed;
            if (errorSeconds >= READY_WINDOW_SECONDS) {
                boolean ready = errorSum / errorSeconds <= READY_ERROR_RPM;
                if (ready && !outtakeReady) gamepad1.Vibrate(READY_RUMBLE_MS);
                outtakeReady = ready;
                errorSum = errorSeconds = 0;
            }
        }
        lastErrorTime = time;
    }

    @Override
    public void stop() {
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (outtakeMotor != null) {
            outtakeMotor.setPower(0);
        }
        if (outtakeMotor != null && originalOuttakePid != null) {
            try { outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, originalOuttakePid); }
            catch (RuntimeException ignored) { }
        }
        closeLog();
        if (follower != null) follower.stop();
        super.stop();
    }

    private void startLog() {
        try {
            File dir = AppUtil.ROBOT_DATA_DIR;
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create data directory");
            File file = File.createTempFile("fulltest-", ".csv", dir);
            log = new BufferedWriter(new FileWriter(file));
            log.write("time_seconds,battery_volts,drive_mode,imu_yaw_rad,field_reference_rad,gp1_left_x,gp1_left_y,gp1_right_x,gp1_slow,gp1_gate_trigger,outtake_on,outtake_target_rpm,outtake_command_ticks_per_second,outtake_actual_rpm,outtake_error_rpm,outtake_ticks_per_second,outtake_position_ticks,outtake_ticks_per_rev,outtake_current_amps,outtake_type,outtake_direction,outtake_pid_p,outtake_pid_i,outtake_pid_d,outtake_pid_f,intake_on,intake_target_rpm,intake_command_ticks_per_second,intake_actual_rpm,intake_error_rpm,intake_ticks_per_second,intake_position_ticks,intake_ticks_per_rev,intake_current_amps,intake_type,intake_direction,intake_pid_p,intake_pid_i,intake_pid_d,intake_pid_f\n");
            log.flush();
            logStatus = file.getAbsolutePath();
        } catch (IOException e) {
            logStatus = "Log error: " + e.getMessage();
            closeLog();
        }
    }

    private void closeLog() {
        if (log == null) return;
        try { log.close(); } catch (IOException e) { logStatus = "Log error: " + e.getMessage(); }
        log = null;
    }

    private String motorRow(DcMotorEx motor, boolean on, int rpm, double ticks, double raw, double actual, double amps, PIDFCoefficients pid) {
        String type = motor.getMotorType().getName().replace("\"", "\"\"");
        return "," + on + "," + rpm + "," + (on ? rpm * ticks / 60 : 0) + "," + actual + "," + ((on ? rpm : 0) - actual)
                + "," + raw + "," + motor.getCurrentPosition() + "," + ticks + "," + amps + ",\"" + type + "\"," + motor.getDirection()
                + (pid == null ? ",NaN,NaN,NaN,NaN" : "," + pid.p + "," + pid.i + "," + pid.d + "," + pid.f);
    }
}

package org.whitneyrobotics.ftc.teamcode.OpMode.TeleOp;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.whitneyrobotics.ftc.teamcode.OpMode.Autonomous.PracticeAuto;
import org.whitneyrobotics.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Practice Teleop")
public class PracticeTeleop extends OpMode {
    // Tuned with OuttakePidDashboard.
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(60, 0.04, 0, 14.4);
    private static final double OUTTAKE_DEFAULT_RPM = 2750;
    private static final double OUTTAKE_RPM_STEP = 20;
    private static final double OUTTAKE_TICKS_PER_REV = 28;
    private static final double OUTTAKE_TOLERANCE_RPM = 75;
    private static final double OUTTAKE_STABLE_SECONDS = 0.3;

    // Swap these if the gate moves the wrong way.
    private static final double GATE_CLOSED = 0;
    private static final double GATE_OPEN = 1;

    private static final double INTAKE_POWER = 0.7;
    private static final double FEED_POWER = 0.45;
    private static final double FEED_SECONDS = 3;
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double SLOW_MODE_SCALE = 0.5;
    private static final double DRIVE_OVERRIDE_DEADBAND = 0.05;

    // Centers of the two shooting zones, in Pedro field inches.
    private static final double[][] SHOOT_TARGETS = {{58, 61}, {58, 87}};
    private static final double AIM_KP = 1.2;
    private static final double AIM_MAX_TURN = 0.6;
    private static final double AIM_TOLERANCE_RADIANS = Math.toRadians(2);

    // Pinpoint integrates on its own; when nothing needs the pose we only read it this often.
    private static final double IDLE_POSE_READ_SECONDS = 0.1;
    private static final double POWER_CHANGE_EPSILON = 0.001;

    private static final String GREEN = "#4CAF50", YELLOW = "#FFC107", RED = "#F44336",
            BLUE = "#42A5F5", ORANGE = "#FF9800", GRAY = "#9E9E9E", WHITE = "#FFFFFF";

    private enum ShotState { IDLE, SPINNING_UP, FEEDING }

    private DcMotorEx fL, bL, fR, bR, outtake;
    private DcMotor intake;
    private Servo gate;
    private PIDFCoefficients originalOuttakePidf;

    private ShotState shotState = ShotState.IDLE;
    private double stableSince = Double.NaN;
    private double feedStartedAt;
    private boolean outtakeEnabled;
    private boolean gateOpen;
    private boolean intakeToggled, lastIntakeTrigger;
    private boolean lastY, lastB, lastA, lastX, lastRightBumper, lastLeftBumper;
    private double outtakeTargetRpm = OUTTAKE_DEFAULT_RPM;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private boolean aiming;
    private boolean fieldCentric;
    private double fieldZeroHeading;
    private boolean lastBack, backComboUsed;
    private double[] aimTarget;
    private List<LynxModule> hubs;
    // Each motor write is a separate hub command, so skip writes that wouldn't change anything.
    private final Map<DcMotor, Double> lastPowers = new HashMap<>();
    private double lastOuttakeCommand = Double.NaN;
    private Pose pose;
    private double nextPoseRead;
    private double lastLoopTime = Double.NaN, loopMs;

    @Override
    public void init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        fL = hardwareMap.get(DcMotorEx.class, "fL");
        bL = hardwareMap.get(DcMotorEx.class, "bL");
        fR = hardwareMap.get(DcMotorEx.class, "fR");
        bR = hardwareMap.get(DcMotorEx.class, "bR");
        // Directions match pedro/Constants.java.
        fL.setDirection(DcMotorSimple.Direction.REVERSE);
        bL.setDirection(DcMotorSimple.Direction.REVERSE);
        fR.setDirection(DcMotorSimple.Direction.FORWARD);
        bR.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx motor : new DcMotorEx[]{fL, bL, fR, bR}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // PIDF is stored on the hub and persists across OpModes, so restore it on stop.
        originalOuttakePidf = outtake.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);
        outtake.setPower(0);

        gate = hardwareMap.get(Servo.class, "outtakeServo");
        setGate(false);

        localizer = Constants.localizer(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        localizer.setPose(PracticeAuto.END_POSE);
        telemetry.addLine("Place robot where Practice Auto ends: " + PracticeAuto.END_POSE);
        telemetry.addLine("Keep robot still during Pinpoint calibration.");
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.setPose(PracticeAuto.END_POSE);
        pose = PracticeAuto.END_POSE;
        fieldZeroHeading = PracticeAuto.END_POSE.heading();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = getRuntime();
        if (!Double.isNaN(lastLoopTime)) loopMs = 0.9 * loopMs + 0.1 * (now - lastLoopTime) * 1000;
        lastLoopTime = now;
        double outtakeRpm = outtake.getVelocity() * 60 / OUTTAKE_TICKS_PER_REV;

        boolean x = gamepad1.x;
        if (fieldCentric || aiming || (x && !lastX) || now >= nextPoseRead) {
            localizer.update();
            pose = localizer.pose();
            nextPoseRead = now + IDLE_POSE_READ_SECONDS;
        }
        boolean poseValid = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());

        if (x && !lastX && poseValid) {
            aimTarget = closestTarget(pose);
            aiming = true;
        }
        lastX = x;
        if (!poseValid) aiming = false;

        boolean y = gamepad1.y, b = gamepad1.b, a = gamepad1.a, rightBumper = gamepad1.right_bumper;
        boolean back = gamepad1.back, leftBumper = gamepad1.left_bumper;
        // Back+bumpers trim outtake speed; they don't toggle the gate or slow mode.
        if (back && rightBumper && !lastRightBumper) {
            outtakeTargetRpm += OUTTAKE_RPM_STEP;
            backComboUsed = true;
        }
        if (back && leftBumper && !lastLeftBumper) {
            outtakeTargetRpm = Math.max(0, outtakeTargetRpm - OUTTAKE_RPM_STEP);
            backComboUsed = true;
        }
        // Back+A re-zeroes field-centric; back alone (on release) toggles drive mode.
        if (back && a && !lastA) {
            if (poseValid) fieldZeroHeading = pose.heading();
            backComboUsed = true;
        }
        if (!back && lastBack) {
            if (!backComboUsed) fieldCentric = !fieldCentric;
            backComboUsed = false;
        }
        lastBack = back;
        if (y && !lastY) outtakeEnabled = !outtakeEnabled;
        if (b && !lastB && shotState == ShotState.IDLE) startShot();
        if (a && !lastA && !back && shotState != ShotState.IDLE) endShot();
        if (rightBumper && !lastRightBumper && !back && shotState == ShotState.IDLE) setGate(!gateOpen);
        lastY = y;
        lastB = b;
        lastA = a;
        lastRightBumper = rightBumper;
        lastLeftBumper = leftBumper;

        updateShot(now, outtakeRpm);

        boolean intakeTrigger = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        if (intakeTrigger && !lastIntakeTrigger) intakeToggled = !intakeToggled;
        lastIntakeTrigger = intakeTrigger;
        double intakePower = shotState == ShotState.FEEDING ? FEED_POWER : intakeToggled ? INTAKE_POWER : 0;
        setPower(intake, intakePower);

        boolean outtakeOn = outtakeEnabled || shotState != ShotState.IDLE;
        double outtakeCommand = outtakeOn ? outtakeTargetRpm * OUTTAKE_TICKS_PER_REV / 60 : 0;
        if (outtakeCommand != lastOuttakeCommand) {
            if (outtakeOn) outtake.setVelocity(outtakeCommand);
            else outtake.setPower(0);
            lastOuttakeCommand = outtakeCommand;
        }

        boolean braking = drive(shotState == ShotState.FEEDING, pose, poseValid);

        boolean outtakeAtSpeed = outtakeOn && Math.abs(outtakeRpm - outtakeTargetRpm) <= OUTTAKE_TOLERANCE_RPM;
        boolean slowMode = gamepad1.left_bumper && !gamepad1.back;
        boolean pinpointReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        telemetry.addData("Loop time", color(Math.round(loopMs * 10) / 10.0 + " ms",
                loopMs < 10 ? GREEN : loopMs < 20 ? YELLOW : RED));
        telemetry.addData("Shot", color(shotState.toString(),
                shotState == ShotState.FEEDING ? GREEN : shotState == ShotState.SPINNING_UP ? YELLOW : GRAY));
        telemetry.addData("Outtake", !outtakeOn ? color("Off", GRAY)
                : outtakeAtSpeed ? color("At speed", GREEN) : color("Spinning up", YELLOW));
        telemetry.addData("Outtake RPM", color(Math.round(outtakeRpm) + " / " + (outtakeOn ? Math.round(outtakeTargetRpm) : 0),
                !outtakeOn ? GRAY : outtakeAtSpeed ? GREEN : YELLOW));
        telemetry.addData("Gate", gateOpen ? color("Open", GREEN) : color("Closed", RED));
        telemetry.addData("Intake", intakePower > 0 ? color("On (" + intakePower + ")", GREEN) : color("Off", GRAY));
        telemetry.addData("Drive mode", !fieldCentric ? color("Robot-centric", WHITE)
                : poseValid ? color("Field-centric", BLUE) : color("Field-centric (no Pinpoint, using robot)", RED));
        telemetry.addData("Slow mode", slowMode ? color("On", YELLOW) : color("Off", GRAY));
        telemetry.addData("Brake hold", braking ? color("Holding", ORANGE) : color("Off", GRAY));
        telemetry.addData("Aim", aiming ? color("Turning to (" + aimTarget[0] + ", " + aimTarget[1] + ")", YELLOW)
                : color("Off", GRAY));
        telemetry.addData("Pinpoint", color(pinpoint.getDeviceStatus().toString(), pinpointReady ? GREEN : RED));
        telemetry.addData("Pose (in, in, deg)", String.format("%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Field zero heading", Math.round(Math.toDegrees(fieldZeroHeading)) + " deg");
        telemetry.update();
    }

    private void startShot() {
        setGate(false);
        stableSince = Double.NaN;
        shotState = ShotState.SPINNING_UP;
    }

    private void endShot() {
        setGate(false);
        stableSince = Double.NaN;
        shotState = ShotState.IDLE;
    }

    private void updateShot(double now, double outtakeRpm) {
        switch (shotState) {
            case SPINNING_UP:
                if (Math.abs(outtakeRpm - outtakeTargetRpm) > OUTTAKE_TOLERANCE_RPM) {
                    stableSince = Double.NaN;
                } else if (Double.isNaN(stableSince)) {
                    stableSince = now;
                } else if (now - stableSince >= OUTTAKE_STABLE_SECONDS) {
                    setGate(true);
                    feedStartedAt = now;
                    shotState = ShotState.FEEDING;
                }
                break;
            case FEEDING:
                if (now - feedStartedAt >= FEED_SECONDS) endShot();
                break;
            default:
                break;
        }
    }

    /** Returns true when the drive is holding a brake instead of following the sticks. */
    private boolean drive(boolean holdBrake, Pose pose, boolean poseValid) {
        double rawForward = -gamepad1.left_stick_y, rawStrafe = gamepad1.left_stick_x, rawTurn = gamepad1.right_stick_x;
        // Driver turning cancels auto-aim.
        if (Math.abs(rawTurn) > DRIVE_OVERRIDE_DEADBAND) aiming = false;

        double aimTurn = 0;
        if (aiming) {
            // Back of the robot faces the target, so aim the front 180 degrees away from it.
            double toTarget = Math.atan2(aimTarget[1] - pose.y(), aimTarget[0] - pose.x());
            double error = AngleUnit.normalizeRadians(toTarget + Math.PI - pose.heading());
            if (Math.abs(error) < AIM_TOLERANCE_RADIANS) {
                aiming = false;
            } else {
                // Pedro heading is counter-clockwise positive; positive turn power spins clockwise.
                aimTurn = -Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, error * AIM_KP));
            }
        }

        boolean driverInput = Math.abs(rawForward) > DRIVE_OVERRIDE_DEADBAND
                || Math.abs(rawStrafe) > DRIVE_OVERRIDE_DEADBAND
                || Math.abs(rawTurn) > DRIVE_OVERRIDE_DEADBAND;
        if (holdBrake && !driverInput && !aiming) {
            for (DcMotorEx motor : new DcMotorEx[]{fL, bL, fR, bR}) setPower(motor, 0);
            return true;
        }

        double scale = gamepad1.left_bumper && !gamepad1.back ? SLOW_MODE_SCALE : 1;
        double forward = cube(rawForward) * scale;
        double strafe = cube(rawStrafe) * scale;
        if (fieldCentric && poseValid) {
            // Rotate stick input from the driver's frame into the robot's frame.
            double theta = pose.heading() - fieldZeroHeading;
            double cos = Math.cos(theta), sin = Math.sin(theta);
            double robotForward = forward * cos - strafe * sin;
            double robotStrafe = forward * sin + strafe * cos;
            forward = robotForward;
            strafe = robotStrafe;
        }
        double turn = aiming ? aimTurn : cube(rawTurn) * scale;

        double fLPower = forward + strafe + turn;
        double bLPower = forward - strafe + turn;
        double fRPower = forward - strafe - turn;
        double bRPower = forward + strafe - turn;
        double max = Math.max(1, Math.max(Math.max(Math.abs(fLPower), Math.abs(bLPower)),
                Math.max(Math.abs(fRPower), Math.abs(bRPower))));
        setPower(fL, fLPower / max);
        setPower(bL, bLPower / max);
        setPower(fR, fRPower / max);
        setPower(bR, bRPower / max);
        return false;
    }

    private static String color(String text, String hex) {
        return "<font color='" + hex + "'><b>" + text + "</b></font>";
    }

    private void setPower(DcMotor motor, double power) {
        Double last = lastPowers.get(motor);
        if (last != null && Math.abs(last - power) < POWER_CHANGE_EPSILON && (power != 0 || last == 0)) return;
        motor.setPower(power);
        lastPowers.put(motor, power);
    }

    private static double[] closestTarget(Pose pose) {
        double[] best = SHOOT_TARGETS[0];
        for (double[] target : SHOOT_TARGETS) {
            if (Math.hypot(target[0] - pose.x(), target[1] - pose.y())
                    < Math.hypot(best[0] - pose.x(), best[1] - pose.y())) best = target;
        }
        return best;
    }

    private void setGate(boolean open) {
        gateOpen = open;
        gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
    }

    @Override
    public void stop() {
        for (DcMotor motor : new DcMotor[]{fL, bL, fR, bR, intake, outtake}) {
            if (motor != null) motor.setPower(0);
        }
        if (outtake != null && originalOuttakePidf != null) {
            outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, originalOuttakePidf);
        }
        if (gate != null) setGate(false);
    }

    private static double cube(double value) {
        return value * value * value;
    }
}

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
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.whitneyrobotics.ftc.teamcode.OpMode.Autonomous.PracticeAuto;
import org.whitneyrobotics.ftc.teamcode.pedro.Constants;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

@TeleOp(name = "Practice Teleop")
public class PracticeTeleop extends OpMode {
    // Tuned with OuttakePidDashboard.
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(60, 0.04, 0, 14.4);
    private static final double OUTTAKE_TICKS_PER_REV = 28;
    private static final double OUTTAKE_TOLERANCE_RPM = 75;
    private static final double OUTTAKE_STABLE_SECONDS = 0.3;

    // Swap these if the gate moves the wrong way.
    private static final double GATE_CLOSED = 0;
    private static final double GATE_OPEN = 1;

    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double DRIVE_OVERRIDE_DEADBAND = 0.05;

    // Centers of the two shooting zones, in Pedro field inches.
    private static final double[][] SHOOT_TARGETS = {{58, 61}, {58, 87}};
    private static final double AIM_KP = 1.2;
    private static final double AIM_TOLERANCE_RADIANS = Math.toRadians(2);

    // Position hold while feeding: power per inch / per radian of error, capped by the brake power setting.
    private static final double HOLD_KP_TRANSLATION = 0.08;
    private static final double HOLD_KP_HEADING = 1.5;

    // Pinpoint integrates on its own; when nothing needs the pose we only read it this often.
    private static final double IDLE_POSE_READ_SECONDS = 0.1;
    private static final double POWER_CHANGE_EPSILON = 0.001;

    private static final String GREEN = "#4CAF50", YELLOW = "#FFC107", RED = "#F44336",
            BLUE = "#42A5F5", ORANGE = "#FF9800", GRAY = "#9E9E9E", WHITE = "#FFFFFF";

    /** One adjustable menu value. Static so tweaks survive OpMode restarts until the app restarts. */
    private static final class Setting {
        final String name, unit;
        final double defaultValue, min, max, step;
        double value;

        Setting(String name, String unit, double defaultValue, double min, double max, double step) {
            this.name = name;
            this.unit = unit;
            this.defaultValue = defaultValue;
            this.min = min;
            this.max = max;
            this.step = step;
            this.value = defaultValue;
        }

        void adjust(int direction) {
            // Round to the step so repeated float adds don't drift (0.45 + 0.05 stays 0.5).
            double next = Math.round((value + direction * step) / step) * step;
            value = Math.max(min, Math.min(max, next));
        }

        String display() {
            String number = step >= 1 ? String.valueOf(Math.round(value)) : String.format("%.2f", value);
            return number + unit;
        }
    }

    private static final Setting SLOW_PERCENT = new Setting("Slow mode speed", "%", 50, 10, 100, 5);
    private static final Setting BRAKE_POWER = new Setting("Brake hold power", "", 0.3, 0, 1, 0.05);
    private static final Setting AIM_SPEED = new Setting("Auto-aim speed", "", 0.6, 0.1, 1, 0.05);
    private static final Setting INTAKE_POWER = new Setting("Intake power", "", 0.7, 0, 1, 0.05);
    private static final Setting FEED_POWER = new Setting("Feed power", "", 0.45, 0, 1, 0.05);
    private static final Setting FEED_SECONDS = new Setting("Feed time", " s", 3, 0.5, 10, 0.5);
    private static final Setting OUTTAKE_RPM = new Setting("Outtake RPM", "", 3100, 0, 6000, 20);
    private static final Setting[] SETTINGS = {
            SLOW_PERCENT, BRAKE_POWER, AIM_SPEED, INTAKE_POWER, FEED_POWER, FEED_SECONDS, OUTTAKE_RPM};
    private static final String[] ACTIONS = {"Reset pose to auto end", "Restore defaults"};
    private static final int MENU_SIZE = SETTINGS.length + ACTIONS.length;

    private enum ShotState { IDLE, SPINNING_UP, FEEDING }

    private enum Button { A, B, X, Y, LEFT_BUMPER, RIGHT_BUMPER, BACK, GUIDE, DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT, LEFT_TRIGGER }

    /** Edge detection for one controller. */
    private static final class Pad {
        private final boolean[] now = new boolean[Button.values().length];
        private final boolean[] before = new boolean[now.length];

        void update(Gamepad gamepad) {
            System.arraycopy(now, 0, before, 0, now.length);
            now[Button.A.ordinal()] = gamepad.a;
            now[Button.B.ordinal()] = gamepad.b;
            now[Button.X.ordinal()] = gamepad.x;
            now[Button.Y.ordinal()] = gamepad.y;
            now[Button.LEFT_BUMPER.ordinal()] = gamepad.left_bumper;
            now[Button.RIGHT_BUMPER.ordinal()] = gamepad.right_bumper;
            now[Button.BACK.ordinal()] = gamepad.back;
            now[Button.GUIDE.ordinal()] = gamepad.guide;
            now[Button.DPAD_UP.ordinal()] = gamepad.dpad_up;
            now[Button.DPAD_DOWN.ordinal()] = gamepad.dpad_down;
            now[Button.DPAD_LEFT.ordinal()] = gamepad.dpad_left;
            now[Button.DPAD_RIGHT.ordinal()] = gamepad.dpad_right;
            now[Button.LEFT_TRIGGER.ordinal()] = gamepad.left_trigger > TRIGGER_THRESHOLD;
        }

        boolean held(Button button) { return now[button.ordinal()]; }
        boolean pressed(Button button) { return now[button.ordinal()] && !before[button.ordinal()]; }
        boolean released(Button button) { return !now[button.ordinal()] && before[button.ordinal()]; }
    }

    // Driver 1 has everything; driver 2 mirrors every non-drive control plus the menu.
    private final Pad driver = new Pad(), operator = new Pad();

    private DcMotorEx fL, bL, fR, bR, outtake;
    private DcMotor intake;
    private Servo gate;
    private PIDFCoefficients originalOuttakePidf;

    private ShotState shotState = ShotState.IDLE;
    private double stableSince = Double.NaN;
    private double feedStartedAt;
    private Pose holdPose;
    private boolean wasFeeding;
    private boolean outtakeEnabled;
    private boolean gateOpen;
    private boolean intakeToggled;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private boolean aiming;
    private boolean fieldCentric;
    private double fieldZeroHeading;
    private boolean backComboUsed;
    private double[] aimTarget;

    private boolean menuOpen;
    private int menuIndex;
    private String menuMessage = "";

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

        driver.update(gamepad1);
        operator.update(gamepad2);
        boolean aimPressed = driver.pressed(Button.X);
        if (fieldCentric || aiming || shotState != ShotState.IDLE || wasFeeding || aimPressed || now >= nextPoseRead) {
            localizer.update();
            pose = localizer.pose();
            nextPoseRead = now + IDLE_POSE_READ_SECONDS;
        }
        boolean poseValid = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());

        // Drive-only controls stay on driver 1: auto-aim, field-centric toggle and re-zero.
        if (aimPressed && poseValid) {
            aimTarget = closestTarget(pose);
            aiming = true;
        }
        if (!poseValid) aiming = false;
        boolean back = driver.held(Button.BACK);
        if (back && driver.pressed(Button.A)) {
            if (poseValid) fieldZeroHeading = pose.heading();
            backComboUsed = true;
        }
        if (back && (driver.pressed(Button.LEFT_BUMPER) || driver.pressed(Button.RIGHT_BUMPER))) backComboUsed = true;
        // Back alone (on release) toggles drive mode.
        if (driver.released(Button.BACK)) {
            if (!backComboUsed) fieldCentric = !fieldCentric;
            backComboUsed = false;
        }

        for (Pad pad : new Pad[]{driver, operator}) {
            updateMenu(pad);
            updateMechanismControls(pad);
        }

        updateShot(now, outtakeRpm, poseValid);

        double intakePower = shotState == ShotState.FEEDING ? FEED_POWER.value
                : intakeToggled ? INTAKE_POWER.value : 0;
        setPower(intake, intakePower);

        boolean outtakeOn = outtakeEnabled || shotState != ShotState.IDLE;
        double outtakeCommand = outtakeOn ? OUTTAKE_RPM.value * OUTTAKE_TICKS_PER_REV / 60 : 0;
        if (outtakeCommand != lastOuttakeCommand) {
            if (outtakeOn) outtake.setVelocity(outtakeCommand);
            else outtake.setPower(0);
            lastOuttakeCommand = outtakeCommand;
        }

        // Hold position only while balls are going into a running outtake (B sequence, or gate open + intake
        // with the outtake on), never for plain LT intaking with the gate closed.
        boolean feeding = shotState == ShotState.FEEDING || (outtakeOn && gateOpen && intakePower > 0);
        if (feeding && !wasFeeding && shotState != ShotState.FEEDING) holdPose = poseValid ? pose : null;
        wasFeeding = feeding;
        String braking = drive(feeding, poseValid);

        boolean outtakeAtSpeed = outtakeOn && Math.abs(outtakeRpm - OUTTAKE_RPM.value) <= OUTTAKE_TOLERANCE_RPM;
        if (menuOpen) addMenuTelemetry();
        telemetry.addData("Loop time", color(Math.round(loopMs * 10) / 10.0 + " ms",
                loopMs < 10 ? GREEN : loopMs < 20 ? YELLOW : RED));
        telemetry.addData("Shot", color(shotState.toString(),
                shotState == ShotState.FEEDING ? GREEN : shotState == ShotState.SPINNING_UP ? YELLOW : GRAY));
        telemetry.addData("Outtake", !outtakeOn ? color("Off", GRAY)
                : outtakeAtSpeed ? color("At speed", GREEN) : color("Spinning up", YELLOW));
        telemetry.addData("Outtake RPM", color(Math.round(outtakeRpm) + " / " + (outtakeOn ? Math.round(OUTTAKE_RPM.value) : 0),
                !outtakeOn ? GRAY : outtakeAtSpeed ? GREEN : YELLOW));
        if (!menuOpen) {
            boolean slowMode = gamepad1.left_bumper && !gamepad1.back;
            boolean pinpointReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            telemetry.addData("Gate", gateOpen ? color("Open", GREEN) : color("Closed", RED));
            telemetry.addData("Intake", intakePower > 0 ? color("On (" + intakePower + ")", GREEN) : color("Off", GRAY));
            telemetry.addData("Drive mode", !fieldCentric ? color("Robot-centric", WHITE)
                    : poseValid ? color("Field-centric", BLUE) : color("Field-centric (no Pinpoint, using robot)", RED));
            telemetry.addData("Slow mode", slowMode ? color("On (" + SLOW_PERCENT.display() + ")", YELLOW) : color("Off", GRAY));
            telemetry.addData("Brake hold", braking == null ? color("Off", GRAY) : color(braking, ORANGE));
            telemetry.addData("Aim", aiming ? color("Turning to (" + aimTarget[0] + ", " + aimTarget[1] + ")", YELLOW)
                    : color("Off", GRAY));
            telemetry.addData("Pinpoint", color(pinpoint.getDeviceStatus().toString(), pinpointReady ? GREEN : RED));
            telemetry.addData("Pose (in, in, deg)", String.format("%.1f, %.1f, %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.addData("Field zero heading", Math.round(Math.toDegrees(fieldZeroHeading)) + " deg");
            telemetry.addLine(color("Guide button (either controller): settings menu", GRAY));
        }
        telemetry.update();
    }

    private void updateMechanismControls(Pad pad) {
        boolean back = pad.held(Button.BACK);
        // Back+bumpers trim outtake speed; they don't toggle the gate or slow mode.
        if (back && pad.pressed(Button.RIGHT_BUMPER)) OUTTAKE_RPM.adjust(1);
        if (back && pad.pressed(Button.LEFT_BUMPER)) OUTTAKE_RPM.adjust(-1);
        if (pad.pressed(Button.Y)) outtakeEnabled = !outtakeEnabled;
        if (pad.pressed(Button.B) && shotState == ShotState.IDLE) startShot();
        if (pad.pressed(Button.A) && !back && shotState != ShotState.IDLE) endShot();
        if (pad.pressed(Button.RIGHT_BUMPER) && !back && shotState == ShotState.IDLE) setGate(!gateOpen);
        if (pad.pressed(Button.LEFT_TRIGGER)) intakeToggled = !intakeToggled;
    }

    private void updateMenu(Pad pad) {
        if (pad.pressed(Button.GUIDE)) {
            menuOpen = !menuOpen;
            menuMessage = "";
        }
        if (!menuOpen) return;
        if (pad.pressed(Button.DPAD_UP)) menuIndex = (menuIndex + MENU_SIZE - 1) % MENU_SIZE;
        if (pad.pressed(Button.DPAD_DOWN)) menuIndex = (menuIndex + 1) % MENU_SIZE;
        if (menuIndex < SETTINGS.length) {
            if (pad.pressed(Button.DPAD_LEFT)) SETTINGS[menuIndex].adjust(-1);
            if (pad.pressed(Button.DPAD_RIGHT)) SETTINGS[menuIndex].adjust(1);
        } else if (pad.pressed(Button.DPAD_RIGHT)) {
            runAction(menuIndex - SETTINGS.length);
        }
    }

    private void runAction(int action) {
        switch (action) {
            case 0:
                localizer.setPose(PracticeAuto.END_POSE);
                pose = PracticeAuto.END_POSE;
                aiming = false;
                menuMessage = "Pose reset to " + PracticeAuto.END_POSE;
                break;
            case 1:
                for (Setting setting : SETTINGS) setting.value = setting.defaultValue;
                menuMessage = "Defaults restored";
                break;
            default:
                break;
        }
    }

    private void addMenuTelemetry() {
        telemetry.addLine(color("SETTINGS", BLUE) + color("  up/down select, left/right change, guide closes", GRAY));
        for (int i = 0; i < MENU_SIZE; i++) {
            boolean selected = i == menuIndex;
            String line;
            if (i < SETTINGS.length) {
                Setting setting = SETTINGS[i];
                boolean changed = Math.abs(setting.value - setting.defaultValue) > 1e-9;
                line = setting.name + ": " + setting.display() + (changed ? " *" : "");
            } else {
                line = ACTIONS[i - SETTINGS.length] + " (press right)";
            }
            telemetry.addLine(selected ? color("&gt; " + line, YELLOW) : color("&nbsp;&nbsp;" + line, WHITE));
        }
        if (!menuMessage.isEmpty()) telemetry.addLine(color(menuMessage, GREEN));
        telemetry.addLine("");
    }

    private void startShot() {
        setGate(false);
        stableSince = Double.NaN;
        shotState = ShotState.SPINNING_UP;
    }

    private void endShot() {
        setGate(false);
        stableSince = Double.NaN;
        holdPose = null;
        shotState = ShotState.IDLE;
    }

    private void updateShot(double now, double outtakeRpm, boolean poseValid) {
        switch (shotState) {
            case SPINNING_UP:
                if (Math.abs(outtakeRpm - OUTTAKE_RPM.value) > OUTTAKE_TOLERANCE_RPM) {
                    stableSince = Double.NaN;
                } else if (Double.isNaN(stableSince)) {
                    stableSince = now;
                } else if (now - stableSince >= OUTTAKE_STABLE_SECONDS) {
                    setGate(true);
                    feedStartedAt = now;
                    holdPose = poseValid ? pose : null;
                    shotState = ShotState.FEEDING;
                }
                break;
            case FEEDING:
                if (now - feedStartedAt >= FEED_SECONDS.value) endShot();
                break;
            default:
                break;
        }
    }

    /** Drives from the sticks; returns a brake-hold description when holding instead, otherwise null. */
    private String drive(boolean holdBrake, boolean poseValid) {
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
                aimTurn = -Math.max(-AIM_SPEED.value, Math.min(AIM_SPEED.value, error * AIM_KP));
            }
        }

        boolean driverInput = Math.abs(rawForward) > DRIVE_OVERRIDE_DEADBAND
                || Math.abs(rawStrafe) > DRIVE_OVERRIDE_DEADBAND
                || Math.abs(rawTurn) > DRIVE_OVERRIDE_DEADBAND;
        if (holdBrake && !driverInput && !aiming) {
            if (BRAKE_POWER.value <= 0 || holdPose == null || !poseValid) {
                setDrive(0, 0, 0, 1);
                return "Motor brake";
            }
            // Push back toward where the robot was when feeding started.
            double ex = holdPose.x() - pose.x(), ey = holdPose.y() - pose.y();
            double heading = pose.heading();
            double cos = Math.cos(heading), sin = Math.sin(heading);
            double forward = (ex * cos + ey * sin) * HOLD_KP_TRANSLATION;
            double strafe = (ex * sin - ey * cos) * HOLD_KP_TRANSLATION;
            double turn = -AngleUnit.normalizeRadians(holdPose.heading() - heading) * HOLD_KP_HEADING;
            setDrive(forward, strafe, turn, BRAKE_POWER.value);
            return "Holding position";
        }
        // Driver took over mid-feed: hold the new spot if they let go again.
        if (holdBrake && driverInput && poseValid) holdPose = pose;

        double scale = gamepad1.left_bumper && !gamepad1.back ? SLOW_PERCENT.value / 100 : 1;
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
        setDrive(forward, strafe, turn, 1);
        return null;
    }

    /** Mecanum mix; wheel powers are scaled down together so none exceeds {@code limit}. */
    private void setDrive(double forward, double strafe, double turn, double limit) {
        double fLPower = forward + strafe + turn;
        double bLPower = forward - strafe + turn;
        double fRPower = forward - strafe - turn;
        double bRPower = forward + strafe - turn;
        double max = Math.max(Math.max(Math.abs(fLPower), Math.abs(bLPower)),
                Math.max(Math.abs(fRPower), Math.abs(bRPower)));
        double divisor = Math.max(1, max / limit);
        setPower(fL, fLPower / divisor);
        setPower(bL, bLPower / divisor);
        setPower(fR, fRPower / divisor);
        setPower(bR, bRPower / divisor);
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

package org.whitneyrobotics.ftc.teamcode.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.whitneyrobotics.ftc.teamcode.Subsystems.Turret;
import org.whitneyrobotics.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * Turret bring-up and spin-correction calibration.
 *
 * <p>Calibration: put the robot at the origin facing +x (the Pinpoint is zeroed there at start) with a goal at
 * TARGET_X/TARGET_Y, by default straight behind the robot at about the ideal shot distance. In AIM mode the turret
 * tracks the goal while you rotate the chassis in place, which sweeps the turret angle. At each angle: shoot, trim
 * with the D-pad until shots go in, press X to save. Spread the points across the turret's range, then press
 * D-pad up to fit and apply the correction. Copy the fitted numbers into Turret.java. Every point is also logged to
 * a CSV in the robot's data folder for the later RPM-vs-distance regression.
 *
 * <p>Motion comp tuning, after the spin fit: drive slowly past the goal while shooting. If the turret visibly lags
 * when the chassis turns, raise Turret.LOOKAHEAD_S. If shots land behind the direction of travel, raise
 * Turret.FLIGHT_TIME_SCALE; ahead of it, lower it. Compare the shown flight time with slow-motion video.
 */
@Config
@TeleOp(name = "Turret Test", group = "Tests")
public class TurretTest extends OpMode {
    public static double TARGET_X = -41, TARGET_Y = 0;
    public static double TEST_RPM = 2750;
    public static double FEED_POWER = 0.45, INTAKE_POWER = 0.7;
    public static double TRIM_STEP_DEG = 0.5, MANUAL_STEP_DEG = 5;
    public static double SLOW_SCALE = 0.4;
    /** Max speed (in/s and deg/s) that still counts as parked when saving calibration points. */
    public static double STILL_SPEED_IPS = 2;

    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(60, 0.04, 0, 14.4);
    private static final double OUTTAKE_TICKS_PER_REV = 28;
    private static final double GATE_CLOSED = 0, GATE_OPEN = 1;

    private enum Mode { AIM, MANUAL }

    /** One saved shot: where the turret was, how fast the wheel was, and the total correction that scored. */
    private static final class Point {
        final double turretDeg, rpm, correctionDeg;

        Point(double turretDeg, double rpm, double correctionDeg) {
            this.turretDeg = turretDeg;
            this.rpm = rpm;
            this.correctionDeg = correctionDeg;
        }
    }

    private Turret turret;
    private PinpointLocalizer localizer;
    private DcMotorEx fL, bL, fR, bR, outtake;
    private DcMotor intake;
    private Servo gate;
    private PIDFCoefficients originalOuttakePidf;
    private Telemetry dash;

    private Mode mode = Mode.AIM;
    private double manualDeg, trimDeg;
    private boolean outtakeOn, intakeOn;
    private final List<Point> points = new ArrayList<>();
    private double[] fit;
    private String status = "";
    private final Gamepad previous = new Gamepad();
    private File log;

    @Override
    public void init() {
        dash = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        turret = new Turret(hardwareMap);
        turret.setAngleDeg(0);

        fL = hardwareMap.get(DcMotorEx.class, "fL");
        bL = hardwareMap.get(DcMotorEx.class, "bL");
        fR = hardwareMap.get(DcMotorEx.class, "fR");
        bR = hardwareMap.get(DcMotorEx.class, "bR");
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
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        originalOuttakePidf = outtake.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);
        gate = hardwareMap.get(Servo.class, "outtakeServo");
        gate.setPosition(GATE_CLOSED);

        localizer = Constants.localizer(hardwareMap);
        localizer.setPose(new Pose(0, 0, 0));
        dash.addLine("Robot at origin facing +x. Goal at (" + TARGET_X + ", " + TARGET_Y + ").");
        dash.addLine("Encoder feedback: " + (turret.hasEncoder() ? "found" : "not configured"));
        dash.update();
    }

    @Override
    public void start() {
        localizer.setPose(new Pose(0, 0, 0));
    }

    @Override
    public void loop() {
        Gamepad g = gamepad1;
        localizer.update();
        Pose pose = localizer.pose();
        double rpm = outtake.getVelocity() * 60 / OUTTAKE_TICKS_PER_REV;

        // A cancels everything that runs on its own.
        if (pressed(g.a, previous.a)) {
            outtakeOn = false;
            intakeOn = false;
            status = "Cancelled";
        }
        if (pressed(g.y, previous.y)) outtakeOn = !outtakeOn;
        if (g.left_trigger > 0.1 && previous.left_trigger <= 0.1) intakeOn = !intakeOn;
        if (pressed(g.back, previous.back)) {
            mode = mode == Mode.AIM ? Mode.MANUAL : Mode.AIM;
            manualDeg = turret.commandedDeg();
        }
        if (pressed(g.guide, previous.guide)) {
            localizer.setPose(new Pose(0, 0, 0));
            status = "Pose reset to origin";
        }

        int dpadX = (pressed(g.dpad_left, previous.dpad_left) ? 1 : 0) - (pressed(g.dpad_right, previous.dpad_right) ? 1 : 0);
        if (mode == Mode.AIM) {
            trimDeg += dpadX * TRIM_STEP_DEG;
            turret.aimAt(localizer.state(), TARGET_X, TARGET_Y, outtakeOn ? rpm : TEST_RPM, trimDeg);
        } else {
            manualDeg += dpadX * MANUAL_STEP_DEG;
            turret.setAngleDeg(manualDeg);
        }

        if (pressed(g.x, previous.x)) savePoint(rpm);
        if (pressed(g.dpad_up, previous.dpad_up)) applyFit();
        if (pressed(g.dpad_down, previous.dpad_down) && !points.isEmpty()) {
            points.remove(points.size() - 1);
            fit = fitCorrection();
            status = "Removed last point";
        }

        boolean feeding = g.right_bumper;
        gate.setPosition(feeding ? GATE_OPEN : GATE_CLOSED);
        intake.setPower(feeding ? FEED_POWER : intakeOn ? INTAKE_POWER : 0);
        if (outtakeOn) outtake.setVelocity(TEST_RPM * OUTTAKE_TICKS_PER_REV / 60);
        else outtake.setPower(0);

        drive(g);
        previous.copy(g);

        dash.addData("Mode", mode + (mode == Mode.AIM ? " (dpad L/R trims)" : " (dpad L/R moves 5 deg)"));
        dash.addData("Turret target / commanded", fmt(turret.targetDeg()) + " / " + fmt(turret.commandedDeg()) + " deg");
        dash.addData("Spin correction + trim", fmt(turret.correctionDeg()) + " + " + fmt(trimDeg) + " deg");
        if (turret.atLimit()) dash.addData("AT LIMIT", "turn chassis " + fmt(turret.unreachableDeg()) + " deg");
        if (turret.hasEncoder()) dash.addData("Turret measured", fmt(turret.measuredDeg()) + " deg");
        dash.addData("Outtake", (outtakeOn ? "On" : "Off") + "  " + Math.round(rpm) + " / " + Math.round(TEST_RPM) + " RPM");
        dash.addData("Est. ball spin / exit speed", Math.round(Turret.estimatedBallSpinRpm(TEST_RPM)) + " RPM / "
                + fmt(Turret.estimatedExitSpeedMps(TEST_RPM)) + " m/s");
        dash.addData("Pose", fmt(pose.x()) + ", " + fmt(pose.y()) + ", " + fmt(Math.toDegrees(pose.heading())) + " deg");
        dash.addData("Distance to goal", fmt(Math.hypot(TARGET_X - pose.x(), TARGET_Y - pose.y())) + " in");
        Velocity velocity = localizer.state().velocity();
        dash.addData("Robot speed", fmt(Math.hypot(velocity.vx, velocity.vy)) + " in/s, "
                + fmt(Math.toDegrees(velocity.omega)) + " deg/s");
        if (mode == Mode.AIM) {
            dash.addData("Motion comp", (Turret.MOTION_COMP_ENABLED ? "On" : "Off") + "  flight " + fmt(turret.flightTimeS())
                    + " s, aim point (" + fmt(turret.virtualX()) + ", " + fmt(turret.virtualY()) + "), shot distance "
                    + fmt(turret.aimDistanceIn()) + " in");
        }
        dash.addData("Saved points", points.size() + (log != null ? "  (" + log.getName() + ")" : ""));
        dash.addData("Fit", fit == null ? "need 3+ points spread across angles"
                : "SPIN_SIN " + fmt(fit[0]) + ", SPIN_COS " + fmt(fit[1]) + ", FIXED_OFFSET " + fmt(fit[2]));
        dash.addData("Live correction", "SPIN_SIN " + fmt(Turret.SPIN_SIN) + ", SPIN_COS " + fmt(Turret.SPIN_COS)
                + ", FIXED_OFFSET " + fmt(Turret.FIXED_OFFSET));
        if (!status.isEmpty()) dash.addLine(status);
        dash.addLine("Y outtake | RB hold feed | LT intake | X save | Up fit+apply | Down undo | Back mode | Guide zero | A cancel");
        dash.update();
    }

    private void savePoint(double rpm) {
        if (mode != Mode.AIM) {
            status = "Switch to AIM mode to save points";
            return;
        }
        if (!outtakeOn) {
            status = "Outtake is off; spin it up and shoot first";
            return;
        }
        // Spin calibration has to be done parked, or motion-comp errors get baked into the spin fit.
        Velocity velocity = localizer.state().velocity();
        if (Math.hypot(velocity.vx, velocity.vy) > STILL_SPEED_IPS || Math.abs(Math.toDegrees(velocity.omega)) > STILL_SPEED_IPS) {
            status = "Robot is moving; stop before saving a calibration point";
            return;
        }
        Point point = new Point(turret.commandedDeg(), rpm, turret.correctionDeg() + trimDeg);
        points.add(point);
        fit = fitCorrection();
        logPoint(point);
        status = "Saved: turret " + fmt(point.turretDeg) + " deg, correction " + fmt(point.correctionDeg) + " deg";
    }

    private void applyFit() {
        if (fit == null) {
            status = "Not enough spread to fit yet";
            return;
        }
        Turret.SPIN_SIN = fit[0];
        Turret.SPIN_COS = fit[1];
        Turret.FIXED_OFFSET = fit[2];
        Turret.REF_RPM = TEST_RPM;
        trimDeg = 0; // the fit now carries what the trim was doing
        status = "Fit applied. Copy the numbers into Turret.java to keep them.";
    }

    /** Least squares for correction = s*(A*sin + B*cos) + C with s = rpm / TEST_RPM. Null if under-determined. */
    private double[] fitCorrection() {
        if (points.size() < 3) return null;
        double[][] m = new double[3][4];
        for (Point p : points) {
            double a = Math.toRadians(p.turretDeg), s = p.rpm / TEST_RPM;
            double[] row = {s * Math.sin(a), s * Math.cos(a), 1};
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) m[i][j] += row[i] * row[j];
                m[i][3] += row[i] * p.correctionDeg;
            }
        }
        // Gauss-Jordan with partial pivoting on the 3x3 normal equations.
        for (int col = 0; col < 3; col++) {
            int pivot = col;
            for (int r = col + 1; r < 3; r++) if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) pivot = r;
            if (Math.abs(m[pivot][col]) < 1e-6) return null;
            double[] tmp = m[col]; m[col] = m[pivot]; m[pivot] = tmp;
            for (int r = 0; r < 3; r++) {
                if (r == col) continue;
                double f = m[r][col] / m[col][col];
                for (int c = col; c < 4; c++) m[r][c] -= f * m[col][c];
            }
        }
        return new double[]{m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]};
    }

    private void logPoint(Point p) {
        try {
            if (log == null) {
                File dir = AppUtil.ROBOT_DATA_DIR;
                if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create data directory");
                log = File.createTempFile("turret-cal-", ".csv", dir);
                try (FileWriter w = new FileWriter(log, true)) {
                    w.write("time_s,deflector_deg,turret_deg,wheel_rpm,correction_deg,distance_in\n");
                }
            }
            Pose pose = localizer.pose();
            try (FileWriter w = new FileWriter(log, true)) {
                w.write(getRuntime() + "," + Turret.DEFLECTOR_DEG + "," + p.turretDeg + "," + p.rpm + ","
                        + p.correctionDeg + "," + Math.hypot(TARGET_X - pose.x(), TARGET_Y - pose.y()) + "\n");
            }
        } catch (IOException e) {
            status = "Log error: " + e.getMessage();
        }
    }

    private void drive(Gamepad g) {
        double scale = g.left_bumper ? SLOW_SCALE : 1;
        double f = cube(-g.left_stick_y) * scale, s = cube(g.left_stick_x) * scale, t = cube(g.right_stick_x) * scale;
        double fLp = f + s + t, bLp = f - s + t, fRp = f - s - t, bRp = f + s - t;
        double max = Math.max(1, Math.max(Math.max(Math.abs(fLp), Math.abs(bLp)), Math.max(Math.abs(fRp), Math.abs(bRp))));
        fL.setPower(fLp / max);
        bL.setPower(bLp / max);
        fR.setPower(fRp / max);
        bR.setPower(bRp / max);
    }

    @Override
    public void stop() {
        for (DcMotor motor : new DcMotor[]{fL, bL, fR, bR, intake, outtake}) if (motor != null) motor.setPower(0);
        if (outtake != null && originalOuttakePidf != null) {
            outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, originalOuttakePidf);
        }
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }

    private static boolean pressed(boolean now, boolean before) { return now && !before; }
    private static double cube(double v) { return v * v * v; }
    private static String fmt(double v) { return String.format("%.2f", v); }
}

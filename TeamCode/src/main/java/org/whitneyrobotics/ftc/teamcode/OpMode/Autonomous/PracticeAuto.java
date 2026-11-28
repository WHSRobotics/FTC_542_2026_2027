package org.whitneyrobotics.ftc.teamcode.OpMode.Autonomous;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.whitneyrobotics.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Practice Auto")
public class PracticeAuto extends OpMode {
    // Same outtake tuning and shot timing as PracticeTeleop.
    private static final PIDFCoefficients OUTTAKE_PIDF = new PIDFCoefficients(60, 0.04, 0, 14.4);
    private static final double OUTTAKE_TARGET_RPM = 2750;
    private static final double OUTTAKE_TICKS_PER_REV = 28;
    private static final double OUTTAKE_TOLERANCE_RPM = 75;
    private static final double OUTTAKE_STABLE_SECONDS = 0.3;
    private static final double GATE_CLOSED = 0;
    private static final double GATE_OPEN = 1;
    private static final double FEED_POWER = 0.45;
    private static final double FEED_SECONDS = 6;

    private enum State { SPINNING_UP, FEEDING, DRIVING, DONE }

    // Poses from the Pedro path factory.
    private static final PoseFactory poses = PoseFactory.degrees();
    // DevTeleop uses this to set the ideal shooting distance.
    public static final Pose START_POSE = poses.of(51.471, 9.0992, 270);
    private final Pose start = START_POSE;
    private final Pose point1 = poses.of(35.7386, 35.0449, 90);
    // PracticeTeleop starts from here.
    public static final Pose END_POSE = poses.of(9.319, 95.1442, 90);
    private final Pose point2 = END_POSE;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private DcMotorEx outtake;
    private DcMotor intake;
    private Servo gate;
    private PIDFCoefficients originalOuttakePidf;
    private State state = State.SPINNING_UP;
    private double stateStartedAt;
    private double stableSince = Double.NaN;
    private boolean fault;

    private Path route() {
        return path(line(start, point1).linear(start, point1), line(point1, point2).constant(point2));
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        follower.setPose(start);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        originalOuttakePidf = outtake.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, OUTTAKE_PIDF);
        outtake.setPower(0);
        gate = hardwareMap.get(Servo.class, "outtakeServo");
        gate.setPosition(GATE_CLOSED);

        telemetry.addLine("Keep robot still during Pinpoint calibration.");
        telemetry.addData("Start pose", start);
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(start);
        follower.update();
        enter(State.SPINNING_UP);
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double outtakeRpm = outtake.getVelocity() * 60 / OUTTAKE_TICKS_PER_REV;
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) fault = true;

        switch (state) {
            case SPINNING_UP:
                outtake.setVelocity(OUTTAKE_TARGET_RPM * OUTTAKE_TICKS_PER_REV / 60);
                if (Math.abs(outtakeRpm - OUTTAKE_TARGET_RPM) > OUTTAKE_TOLERANCE_RPM) stableSince = Double.NaN;
                else if (Double.isNaN(stableSince)) stableSince = now;
                boolean stable = !Double.isNaN(stableSince) && now - stableSince >= OUTTAKE_STABLE_SECONDS;
                if (stable) {
                    gate.setPosition(GATE_OPEN);
                    enter(State.FEEDING);
                }
                break;
            case FEEDING:
                outtake.setVelocity(OUTTAKE_TARGET_RPM * OUTTAKE_TICKS_PER_REV / 60);
                intake.setPower(FEED_POWER);
                if (now - stateStartedAt >= FEED_SECONDS) {
                    intake.setPower(0);
                    outtake.setPower(0);
                    gate.setPosition(GATE_CLOSED);
                    if (fault) {
                        enter(State.DONE);
                    } else {
                        follower.follow(route());
                        enter(State.DRIVING);
                    }
                }
                break;
            case DRIVING:
                if (fault) {
                    follower.stop();
                    enter(State.DONE);
                }
                break;
            case DONE:
                break;
        }
        follower.update();

        telemetry.addData("State", state);
        telemetry.addData("Outtake RPM", Math.round(outtakeRpm));
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Status", fault ? "Pinpoint not ready: path skipped/stopped" : follower.mode());
        telemetry.addData("Pose", follower.pose());
        telemetry.update();
    }

    private void enter(State next) {
        state = next;
        stateStartedAt = getRuntime();
        stableSince = Double.NaN;
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
        for (String name : new String[]{"fL", "bL", "fR", "bR"}) {
            hardwareMap.get(DcMotor.class, name).setPower(0);
        }
        if (intake != null) intake.setPower(0);
        if (outtake != null) {
            outtake.setPower(0);
            if (originalOuttakePidf != null) {
                outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, originalOuttakePidf);
            }
        }
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }
}

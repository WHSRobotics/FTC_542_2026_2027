package org.whitneyrobotics.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * goBILDA turret driven by an Axon MAX in servo (position) mode, carrying the deflector hood.
 *
 * <p>The flywheel is fixed to the chassis and fires straight up; only the deflector turns. The single-wheel ramp
 * puts spin on the ball about the flywheel axle, which stays fixed to the robot while the deflector rotates, so the
 * friction kick off the deflector changes direction with turret angle. Turned to face along the ramp, the kick stays
 * in the shot's vertical plane (changes distance, not direction). Turned 90 degrees from that, it pushes the ball
 * sideways. That makes the sideways error roughly a sine of turret angle, scaled by wheel speed, which is what
 * {@link #spinCorrectionDeg} models: (rpm / REF_RPM) * (SPIN_SIN * sin(a) + SPIN_COS * cos(a)) + FIXED_OFFSET.
 * The coefficients come from TurretTest's calibration fit. Recalibrate after swapping the 60/75 degree deflector.
 *
 * <p>Shooting on the move ({@link #aimAt(MotionState, double, double, double, double)}): the pose is first pushed
 * forward by LOOKAHEAD_S using the Pinpoint's velocity, because the robot keeps moving while the servo swings and the
 * ball feeds. Then, since the ball keeps the robot's velocity after it leaves, the turret aims at a "virtual target":
 * the real target shifted back by robot velocity * flight time. Flight time = distance / the ball's horizontal speed,
 * which depends on the virtual target's distance, so that settles over a few passes.
 *
 * <p>Angles: turret 0 = deflector shooting straight out the back of the robot (matches the teleop auto-aim, which
 * turns the back toward the goal). Positive = counter-clockwise seen from above, same as Pedro headings.
 */
@Config
public class Turret {
    // ----- Hardware: verify every one of these on the robot. -----
    public static String SERVO_NAME = "turret";
    /** Optional analog feedback (Axon 4th wire). Leave unconfigured if not wired. */
    public static String ENCODER_NAME = "turretEncoder";
    /** Travel programmed into the Axon with the Axon programmer, in servo degrees over the full 0..1 range. */
    public static double SERVO_RANGE_DEG = 180;
    /** Servo degrees per turret degree, from the goBILDA turret kit gearing. 1 = direct drive. */
    public static double GEAR_RATIO = 1;
    /** Servo position (0..1) where the deflector points straight back. */
    public static double SERVO_CENTER = 0.5;
    /** Flip if positive angles turn the turret clockwise. */
    public static boolean REVERSED = false;
    /** Soft limits so the turret never hits cables or the frame, in turret degrees. */
    public static double MIN_DEG = -90, MAX_DEG = 90;
    /** Analog feedback: volts at 360 servo degrees and the servo-degree reading at turret 0. */
    public static double ENCODER_MAX_VOLTS = 3.3, ENCODER_ZERO_DEG = 180;

    // ----- Shooter geometry, used for estimates and to label test data. -----
    /** Launch angle above horizontal the deflector gives (assumed: the 75 or 60 degree version). */
    public static double DEFLECTOR_DEG = 75;
    /** Where the deflector sits relative to the robot center, inches: +forward, +left. */
    public static double SHOOTER_FORWARD_IN = 0, SHOOTER_LEFT_IN = 0;
    public static double WHEEL_DIAMETER_MM = 72;
    public static double BALL_DIAMETER_MM = 127; // DECODE artifact, 5 in
    /** Fraction of ideal rolling actually reached; 1 = no slip. Lower it if measured exit speed is lower. */
    public static double GRIP = 1;

    // ----- Spin correction, fitted in TurretTest. All 0 = no correction. -----
    public static double REF_RPM = 2750;
    public static double SPIN_SIN = 0, SPIN_COS = 0, FIXED_OFFSET = 0;
    public static boolean CORRECTION_ENABLED = true;

    // ----- Shooting on the move. -----
    public static boolean MOTION_COMP_ENABLED = true;
    /** Seconds from the turret command to the ball leaving: loop delay + servo swing + feed. */
    public static double LOOKAHEAD_S = 0.15;
    /** Multiplies the estimated flight time. Raise it if moving shots land behind where the robot was heading. */
    public static double FLIGHT_TIME_SCALE = 1;
    /** Ignore robot speed below this (in/s) so Pinpoint noise doesn't jitter the turret while parked. */
    public static double MIN_SPEED_IPS = 1;

    private final ServoImplEx servo;
    private final AnalogInput encoder;
    private double targetDeg, commandedDeg, correctionDeg, unreachableDeg;
    private double flightTimeS, aimDistanceIn, virtualX, virtualY;
    private Pose predictedPose;

    public Turret(HardwareMap hardwareMap) {
        servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        // Axon servos accept the full 500-2500 us range; the SDK default (600-2400) wastes travel.
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        encoder = hardwareMap.tryGet(AnalogInput.class, ENCODER_NAME);
    }

    /** Points the deflector at a turret angle (robot frame, before spin correction). */
    public void setAngleDeg(double deg) {
        targetDeg = deg;
        correctionDeg = 0;
        apply(deg);
    }

    /** Aims at a field point from a stationary pose. See {@link #aimAt(MotionState, double, double, double, double)}. */
    public double aimAt(Pose robot, double fieldX, double fieldY, double wheelRpm, double trimDeg) {
        return aimAt(MotionState.ofVelocity(robot, Velocity.zero()), fieldX, fieldY, wheelRpm, trimDeg);
    }

    /**
     * Aims at a field point, leading for robot motion (field-frame Pinpoint velocity) and adding spin correction.
     * Returns the degrees the chassis still has to turn (counter-clockwise positive) when the turret hits a limit.
     */
    public double aimAt(MotionState state, double fieldX, double fieldY, double wheelRpm, double trimDeg) {
        Pose pose = state.pose();
        Velocity v = state.velocity();
        boolean moving = MOTION_COMP_ENABLED && v != null
                && (Math.hypot(v.vx, v.vy) > MIN_SPEED_IPS || Math.abs(v.omega) > Math.toRadians(MIN_SPEED_IPS));
        double vx = moving ? v.vx : 0, vy = moving ? v.vy : 0, omega = moving ? v.omega : 0;

        // Where the robot will be when the ball actually leaves.
        double t = MOTION_COMP_ENABLED ? LOOKAHEAD_S : 0;
        double heading = pose.heading() + omega * t;
        predictedPose = new Pose(pose.x() + vx * t, pose.y() + vy * t, heading);

        // Deflector position and velocity in the field; spinning the chassis also swings an off-center deflector.
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double offsetX = SHOOTER_FORWARD_IN * cos - SHOOTER_LEFT_IN * sin;
        double offsetY = SHOOTER_FORWARD_IN * sin + SHOOTER_LEFT_IN * cos;
        double shooterX = predictedPose.x() + offsetX, shooterY = predictedPose.y() + offsetY;
        double shooterVx = vx - omega * offsetY, shooterVy = vy + omega * offsetX;

        // The ball carries the shooter's velocity, so aim at where the target sits relative to that motion.
        double horizontalSpeed = horizontalSpeedIps(wheelRpm);
        virtualX = fieldX;
        virtualY = fieldY;
        flightTimeS = 0;
        for (int i = 0; i < 4; i++) {
            aimDistanceIn = Math.hypot(virtualX - shooterX, virtualY - shooterY);
            flightTimeS = horizontalSpeed > 0 ? aimDistanceIn / horizontalSpeed * FLIGHT_TIME_SCALE : 0;
            virtualX = fieldX - shooterVx * flightTimeS;
            virtualY = fieldY - shooterVy * flightTimeS;
        }
        aimDistanceIn = Math.hypot(virtualX - shooterX, virtualY - shooterY);

        double toTarget = Math.atan2(virtualY - shooterY, virtualX - shooterX);
        targetDeg = Math.toDegrees(AngleUnit.normalizeRadians(toTarget - heading - Math.PI));
        // The spin correction depends on where the turret ends up, so settle it with a couple of passes.
        double command = targetDeg + trimDeg;
        correctionDeg = 0;
        for (int i = 0; i < 3; i++) {
            correctionDeg = CORRECTION_ENABLED ? spinCorrectionDeg(command, wheelRpm) : 0;
            command = targetDeg + trimDeg + correctionDeg;
        }
        apply(command);
        return unreachableDeg;
    }

    /** Ball's horizontal speed over the ground relative to the robot, inches per second. */
    public static double horizontalSpeedIps(double wheelRpm) {
        return estimatedExitSpeedMps(wheelRpm) * Math.cos(Math.toRadians(DEFLECTOR_DEG)) / 0.0254;
    }

    /** Extra turret degrees needed at this turret angle and wheel speed to cancel the spin's sideways kick. */
    public static double spinCorrectionDeg(double turretDeg, double wheelRpm) {
        double a = Math.toRadians(turretDeg);
        double scale = REF_RPM > 0 ? wheelRpm / REF_RPM : 1;
        return scale * (SPIN_SIN * Math.sin(a) + SPIN_COS * Math.cos(a)) + FIXED_OFFSET;
    }

    /** Ideal rolling between one wheel and a fixed ramp: the ball spins at wheel RPM * wheel dia / (2 * ball dia). */
    public static double estimatedBallSpinRpm(double wheelRpm) {
        return GRIP * wheelRpm * WHEEL_DIAMETER_MM / (2 * BALL_DIAMETER_MM);
    }

    /** Ideal rolling: the ball's center moves at half the wheel's surface speed. */
    public static double estimatedExitSpeedMps(double wheelRpm) {
        return GRIP * wheelRpm / 60 * Math.PI * WHEEL_DIAMETER_MM / 1000 / 2;
    }

    private void apply(double deg) {
        double min = Math.max(MIN_DEG, physicalLimitDeg(-1));
        double max = Math.min(MAX_DEG, physicalLimitDeg(1));
        commandedDeg = Math.max(min, Math.min(max, deg));
        unreachableDeg = deg - commandedDeg;
        double sign = REVERSED ? -1 : 1;
        servo.setPosition(SERVO_CENTER + sign * commandedDeg * GEAR_RATIO / SERVO_RANGE_DEG);
    }

    /** Furthest turret angle the servo can reach in one direction before running out of 0..1. */
    private static double physicalLimitDeg(int direction) {
        double sign = REVERSED ? -1 : 1;
        double room = direction * sign > 0 ? 1 - SERVO_CENTER : SERVO_CENTER;
        return direction * room * SERVO_RANGE_DEG / GEAR_RATIO;
    }

    public double targetDeg() { return targetDeg; }
    public double commandedDeg() { return commandedDeg; }
    public double correctionDeg() { return correctionDeg; }
    public double unreachableDeg() { return unreachableDeg; }
    public boolean atLimit() { return Math.abs(unreachableDeg) > 1e-6; }
    public boolean hasEncoder() { return encoder != null; }
    /** From the last moving aim: estimated flight time, distance to the virtual target, and the predicted pose. */
    public double flightTimeS() { return flightTimeS; }
    /** Distance the shot must actually cover relative to the robot; use this for RPM-vs-distance later. */
    public double aimDistanceIn() { return aimDistanceIn; }
    public double virtualX() { return virtualX; }
    public double virtualY() { return virtualY; }
    public Pose predictedPose() { return predictedPose; }

    /** Turret angle from the analog feedback, or NaN when it isn't wired. */
    public double measuredDeg() {
        if (encoder == null) return Double.NaN;
        double servoDeg = encoder.getVoltage() / ENCODER_MAX_VOLTS * 360;
        double sign = REVERSED ? -1 : 1;
        return sign * AngleUnit.normalizeDegrees(servoDeg - ENCODER_ZERO_DEG) / GEAR_RATIO;
    }

    public void disable() {
        servo.setPwmDisable();
    }
}

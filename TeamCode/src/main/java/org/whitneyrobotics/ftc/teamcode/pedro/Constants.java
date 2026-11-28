package org.whitneyrobotics.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    // Match the working outtake test's Driver Station motor names.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fL");
        c.frontRightName.set("fR");
        c.backLeftName.set("bL");
        c.backRightName.set("bR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.697149862454632);
        c.yPodOffset.set(-0.3190248594509335);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight AutoTune results.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.31111069945995407);
        Controller secondaryTranslationalForward = Controller.proportional(0.11494709041946018);
        Controller primaryTranslationalLateral = Controller.proportional(0.4147481241408762);
        Controller secondaryTranslationalLateral = Controller.proportional(0.15323834959607155);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.012052301809148416));
        c.brake.set(Controller.proportionalFeedforward(0.010244456537776154));

        c.headingFeedback.set(Controller.proportional(4.67974500071654));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056647593085538045, 0.004432287409729242));

        c.linearBrakeCoefficients.set(Matrix.diag(0.11641807362517245, 0.06377789199311723));
        c.quadraticBrakeCoefficients.set(Matrix.diag(9.367920806144857E-4, 0.0017103277207496236));

        c.maxAchievableForwardVelocity.set(80.37289131416651);
        c.maxAchievableStrafeVelocity.set(64.81558223127382);
        c.naturalForwardDeceleration.set(28.35828529746775);
        c.naturalStrafeDeceleration.set(57.60176933978852);
    });

    public static Mecanum drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    public static Foresight foresight() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), foresight());
    }
}

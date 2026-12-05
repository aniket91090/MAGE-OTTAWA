package org.firstinspires.ftc.teamcode.pedro;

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
import org.firstinspires.ftc.teamcode.config;

/**
 * Pedro 3.0.2 setup. Drivetrain + Pinpoint read from config.java so they match teleop exactly.
 *
 * TUNING (web tuner at http://192.168.43.1:10158 while connected to the robot wifi):
 *   1. "Mecanum Tuner"  -> only if the robot drives wrong. Paste the directions into drivetrainConfig.
 *   2. "Pinpoint Tuner" -> only if localization is off. Paste offsets/directions into config.java (odometry_*).
 *   3. "Foresight Tuner" -> REQUIRED. Paste the generated block over foresightConfig below.
 *   4. "Tests" -> Line / Curve to check it drives right.
 */
public class Constants {

    // Same names/directions as subsystems/drivetrain.java (teleop drives fine with all FORWARD).
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(config.front_left_motor_name);   // "back_left_motor" (names are swapped on the bot)
        c.backLeftName.set(config.back_left_motor_name);     // "front_left_motor"
        c.frontRightName.set(config.front_right_motor_name); // "front_right_motor"
        c.backRightName.set(config.back_right_motor_name);   // "back_right_motor"
        c.frontLeftDirection.set(config.drivetrain_motor_direction);  // FORWARD, same as teleop
        c.backLeftDirection.set(config.drivetrain_motor_direction);
        c.frontRightDirection.set(config.drivetrain_motor_direction);
        c.backRightDirection.set(config.drivetrain_motor_direction);
    });

    // Same pinpoint setup as subsystems/odometry.java, so Pedro poses use the same field frame (inches, 0..144).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.8798945869986468);
        c.yPodOffset.set(-4.560814204178458);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ===== PLACEHOLDER VALUES — RUN THE FORESIGHT TUNER AND PASTE ITS OUTPUT OVER THIS WHOLE BLOCK =====
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1);
                Controller secondaryTranslationalForward = Controller.proportional(0.03);
                Controller primaryTranslationalLateral = Controller.proportional(0.1);
                Controller secondaryTranslationalLateral = Controller.proportional(0.03);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01));
                c.brake.set(Controller.proportionalFeedforward(0.01));

                c.headingFeedback.set(Controller.proportional(1.0));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.01));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05, 0.05));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

                c.maxAchievableForwardVelocity.set(55.0);
                c.maxAchievableStrafeVelocity.set(45.0);
                c.naturalForwardDeceleration.set(40.0);
                c.naturalStrafeDeceleration.set(60.0);
            }
    );
    // ===================================================================================================

    public static Mecanum drivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    public static Foresight algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(localizer(h), drivetrain(h), algorithm());
    }
}

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

public class config {
    //ODOMETRY
    public enum AllianceColor {RED, BLUE}

    public static AllianceColor alliance;
    public static double startingX, startingY, startingH;
    public static double fieldYsize = 144.0;
    public static double fieldXsize = 144.0;

    //MOTOR ZERO POWER BEHAVIOR
    public static final DcMotor.ZeroPowerBehavior drivetrain_motor_zeropowerbehavior = DcMotor.ZeroPowerBehavior.BRAKE;
    public static final DcMotor.ZeroPowerBehavior motor_zeropowerbehavior = DcMotor.ZeroPowerBehavior.FLOAT;

    //DRIVETRAIN
    public static final DcMotorEx.RunMode drivetrain_motor_runmode = DcMotorEx.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotorSimple.Direction drivetrain_motor_direction = DcMotorSimple.Direction.FORWARD;
    public static final String front_left_motor_name = "back_left_motor";
    public static final String back_left_motor_name = "front_left_motor";
    public static final String front_right_motor_name = "front_right_motor";
    public static final String back_right_motor_name = "back_right_motor";
    public static final double half_rotation_deg = 175;

    //ODOMETRY
    public static final String pinpoint_name = "pinpoint";
    public static GoBildaPinpointDriver.GoBildaOdometryPods odometry_pod_type = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static double odometry_x_offset = -2.6875; //distance from center horizontally +Left -Right
    public static double odometry_y_offset = -5.0625; //distance from center vertically +Fwd -Bwd
    public static double bot_width = 13.375;
    public static double bot_length = 17.375;
    public static DistanceUnit odometry_distance_unit = DistanceUnit.INCH;
    public static AngleUnit odometry_angle_unit = AngleUnit.DEGREES;
    public static GoBildaPinpointDriver.EncoderDirection x_pod_direction = GoBildaPinpointDriver.EncoderDirection.REVERSED; //FWD is +x fwd -x bwd
    public static GoBildaPinpointDriver.EncoderDirection y_pod_direction = GoBildaPinpointDriver.EncoderDirection.REVERSED; //FWD is +y left -y right

    //INTAKE
    public static final DcMotorEx.RunMode intake_motor_runmode = DcMotorEx.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotorSimple.Direction intake_motor_direction = DcMotorSimple.Direction.REVERSE;
    public static final String intake_motor_name = "intake_motor";

    public static final String flower1_axon_name = "flower1";
    public static final double flower1_axon_degrees_min = 0.0;
    public static final double flower1_axon_degrees_max = 90.0;
    public static final double flower1_axon_degrees = flower1_axon_degrees_max - flower1_axon_degrees_min;
    public static final String flower2_axon_name = "flower2";
    public static final double flower2_axon_degrees_min = 0.0;
    public static final double flower2_axon_degrees_max = 90.0;
    public static final double flower2_axon_degrees = flower2_axon_degrees_max - flower2_axon_degrees_min;
    //TRANSFER
    public static final DcMotorEx.RunMode transfer_motor_runmode = DcMotorEx.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotorSimple.Direction transfer_motor_direction = DcMotorSimple.Direction.FORWARD;
    public static final String transfer_motor_name = "transfer_motor";
    public static final double transfer_cap = 1.0;

    //OUTTAKE
    public static final DcMotorEx.RunMode flywheel_motor_runmode = DcMotorEx.RunMode.RUN_WITHOUT_ENCODER;
    public static final DcMotorEx.ZeroPowerBehavior flywheel_motor_zeropowerbehavior = DcMotorEx.ZeroPowerBehavior.FLOAT;
    public static double flywheel_max_bias = -0.22;
    public static double voltageCompBase = 2.5;
    public static double flywheel_kS = 0.000;
    public static double flywheel_kV = 0.00019;
    public static double flywheel_kP = 0.0000;
    public static double flywheel_kI = 0.00000;
    public static double flywheel_i_zone = 300.0;
    public static double flywheel_i_max = 0.3;
    public static double flywheel_boost_threshold = 220.0;
    public static double flywheel_filter_alpha = 0.8;
    public static final DcMotorEx.RunMode aim_motor_runmode = DcMotorEx.RunMode.RUN_USING_ENCODER;
    public static final DcMotor.ZeroPowerBehavior aim_motor_zeropowerbehavior = DcMotor.ZeroPowerBehavior.BRAKE;
    public static final DcMotorSimple.Direction flywheel_motor_direction = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction aim_motor_direction = DcMotorSimple.Direction.FORWARD;
    public static final String flywheel_motor_name = "flywheel";
    public static final String aim_motor_name = "outtake_motor";
    public static final double flywheel_ppr = 28.0;
    public static final double shooting_rpm = 3475.0;
    public static final double shooting_error_threshold = 67.0;
    public static final double shoot_time = 0.7;
    public static final double aim_tpr = 537.69;
    public static final double aim_gear_ratio = (56.0 / 22.0);
    public static final double aim_ticks_per_degree = (aim_tpr * aim_gear_ratio) / 360.0;
    public static final double aim_error_threshold = 0.5;
    public static double aim_soft_limit = 180.0;
    public static double aim_hard_limit = 180.0;
    //public static double aim_k1 = 0.0152;    // LQR
    public static double aim_k1 = .02;    // LQR
    //public static double aim_k2 = 0.00052;
    public static double aim_k2 = 0.00052;
    //public static double aim_kS = 0.00250;
    public static double aim_kS = 0.0011;
    //public static double aim_kV = 0.00158;
    public static double aim_kV = 0.0016;
    public static double aim_deadband = 0.7;
    public static final String ball_stopper_axon_name = "hood";
    public static final double ball_stopper_axon_voltage_min = 0.0;
    public static final double ball_stopper_axon_voltage_max = 0.9;
    public static final double ball_stopper_axon_degrees_min = 0.0;
    public static final double ball_stopper_axon_degrees_max = 90.0;
    public static final double ball_stopper_axon_degrees = ball_stopper_axon_degrees_max - ball_stopper_axon_degrees_min;
    public static final double ball_stopper_axon_volts_per_degree = (ball_stopper_axon_voltage_max - ball_stopper_axon_voltage_min) / ball_stopper_axon_degrees;

    //OUTTAKE HUSKYLENS
    public static final String april_tag_family = "36h11";

    public enum HIVE { //right hand robotics, horizontal/vert, (Y, X, List.of(AprilTagID 1, 2, 3, 4)
        RED_SCORING(90.0, 90.0, List.of(30, 31, 32, 33)),
        RED_AUDIENCE(90.0, 54.0, List.of(34, 35, 36, 37)),
        BLUE_SCORING(54.0, 90.0, List.of(42, 43, 44, 45)),
        BLUE_AUDIENCE(54.0, 54.0, List.of(38, 39, 40, 41));

        public final double y;
        public final double x;
        public final List aprilTagList;

        HIVE(double y, double x, List aprilTagList) {
            this.y = y;
            this.x = x;
            this.aprilTagList = aprilTagList;
        }
    }

    public static double deadzoneMinY = 54.0;
    public static double deadzoneMaxY = 90.0;
    public static double deadzoneMinX = 54.0;
    public static double deadzoneMaxX = 90.0;
    public static double gravity = 386.2;
    public static double pollen_radius = 1.35;
    public static double target_height = 55.0;
    public static double rhino_diameter = 2.835;
    public static double exit_height = 10.0;
    public static double exit_center = exit_height + pollen_radius;
    public static double shooter_offset = 1.1;
    public static double launch_angle_rad = Math.toRadians(58);
    public static double transfer_efficiency = 0.4;
    public static double targetRPM = 3615.0;
    public static double[][] RPMPoints = { //hyp, rpm
            {40.0, 3350.0},
            {46.0, 3345.0},
            {52.0, 3365.0},
            {58.0, 3385.0},
            {64.0, 3405.0},
            {70.0, 3425.0},
    };
    public static double flowerUpTime = 0.8;
    public static double flowerDownTime = 0.63;

    //AUTO (RedFarCorner)
    public static double auto_shoot_rpm = targetRPM;     // same rpm teleop shoots with from the corner
    public static double auto_rpm_tolerance = 100.0;     // only feed when within this many rpm of target
    public static double auto_spinup_timeout = 3.0;      // feed anyway after this long
    public static double auto_feed_time = 5.0;           // total time to dump the 4 preloads
    public static double auto_transfer_power = 1.0;
    public static double auto_intake_feed_power = 1.0;   // pushes preloads into the transfer; 0 = intake off
    public static double auto_bail_time = 22.0;          // stop shooting and go park at this match time
}
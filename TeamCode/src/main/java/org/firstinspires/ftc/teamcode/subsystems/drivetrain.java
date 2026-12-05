package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config;

public class drivetrain {
    private final DcMotor FL, BL, FR, BR;
    private final Gamepad gamepad1;
    private final Gamepad gamepad2;
    private final Telemetry telemetry;
    private boolean yWasPressed = false;
    private boolean yIsRunning = false;
    private double yRunH;
    private final double sideAngle;

    public drivetrain(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2, Telemetry telemetry) {
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        this.telemetry = telemetry;

        sideAngle = (config.alliance == config.AllianceColor.BLUE) ? Math.PI / 2 : -Math.PI / 2;

        FL = hardwareMap.get(DcMotor.class, config.front_left_motor_name);
        BL = hardwareMap.get(DcMotor.class, config.back_left_motor_name);
        FR = hardwareMap.get(DcMotor.class, config.front_right_motor_name);
        BR = hardwareMap.get(DcMotor.class, config.back_right_motor_name);

        FL.setDirection(config.drivetrain_motor_direction);
        BL.setDirection(config.drivetrain_motor_direction);
        FR.setDirection(config.drivetrain_motor_direction);
        BR.setDirection(config.drivetrain_motor_direction);

        FL.setMode(config.drivetrain_motor_runmode);
        BL.setMode(config.drivetrain_motor_runmode);
        FR.setMode(config.drivetrain_motor_runmode);
        BR.setMode(config.drivetrain_motor_runmode);

        FL.setZeroPowerBehavior(config.drivetrain_motor_zeropowerbehavior);
        BL.setZeroPowerBehavior(config.drivetrain_motor_zeropowerbehavior);
        FR.setZeroPowerBehavior(config.drivetrain_motor_zeropowerbehavior);
        BR.setZeroPowerBehavior(config.drivetrain_motor_zeropowerbehavior);
    }

    public void gamepad1_drive() {
        if (gamepad1 != null) {
            gamepad_drive(gamepad1);
        }
    }

    public void gamepad2_drive() {
        if (gamepad2 != null) {
            gamepad_drive(gamepad2);
        }
    }

    public void gamepad_drive(Gamepad gamepad) {
        //double x = (config.alliance == config.AllianceColor.BLUE) ? gamepad.right_stick_x : -gamepad.right_stick_x;
        //double y = (config.alliance == config.AllianceColor.BLUE) ? gamepad.right_stick_y : -gamepad.right_stick_y;
        double x = gamepad.right_stick_x;
        double y = -gamepad.right_stick_y;
        double rotation = gamepad.left_stick_x;

        double r = Math.hypot(x, y);
        double robotAngle = (Math.atan2(y, x) - Math.PI / 4) - odometry.hrad + sideAngle;

        double frontLeftPower  = (r * Math.cos(robotAngle)) + rotation;
        double backLeftPower   = (r * Math.sin(robotAngle)) + rotation;
        double frontRightPower = (r * Math.sin(robotAngle)) - rotation;
        double backRightPower  = (r * Math.cos(robotAngle)) - rotation;

        double denominator = Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        );

        if (denominator > 1.0) {
            frontLeftPower  /= denominator;
            backLeftPower   /= denominator;
            frontRightPower /= denominator;
            backRightPower  /= denominator;
        }

        checkY(gamepad);

        if (yIsRunning) {
            frontLeftPower = 1.0;
            frontRightPower = -1.0;
            backLeftPower = 1.0;
            backRightPower = -1.0;
        }

        FL.setPower(frontLeftPower);
        BL.setPower(backLeftPower);
        FR.setPower(frontRightPower);
        BR.setPower(backRightPower);

        telemetry.addData("FC Drive Angle: ", Math.toDegrees(robotAngle));
        telemetry.addData("Drive Magnitude: ", r);
    }

    private void checkY(Gamepad gamepad) {
        boolean yNow = gamepad.y;
        if (yNow && !yWasPressed && !yIsRunning) {
            yIsRunning = true;
            yRunH = odometry.h;
        }
        if (yIsRunning) {
            yIsRunning = Math.abs(odometry.h - yRunH) < config.half_rotation_deg;
        }
        yWasPressed = yNow;
    }

    public void drive(double x, double y, double rotation) {
        double r = Math.hypot(x, y);
        double robotAngle = (Math.atan2(y, x) - Math.PI / 4) - odometry.hrad + sideAngle;
        double fl = r * Math.cos(robotAngle) + rotation;
        double bl = r * Math.sin(robotAngle) + rotation;
        double fr = r * Math.sin(robotAngle) - rotation;
        double br = r * Math.cos(robotAngle) - rotation;
        double d = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br)));
        if (d > 1.0) { fl /= d; bl /= d; fr /= d; br /= d; }
        FL.setPower(fl); BL.setPower(bl); FR.setPower(fr); BR.setPower(br);
    }
    public void stop() { drive(0, 0, 0); }
}
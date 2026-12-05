package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config;

@Autonomous(name = "Forward 1s", group = "Auto")
public class Blue1tip extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotor FL = hardwareMap.get(DcMotor.class, config.front_left_motor_name);
        DcMotor BL = hardwareMap.get(DcMotor.class, config.back_left_motor_name);
        DcMotor FR = hardwareMap.get(DcMotor.class, config.front_right_motor_name);
        DcMotor BR = hardwareMap.get(DcMotor.class, config.back_right_motor_name);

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

        ElapsedTime timer = new ElapsedTime();

        waitForStart();

        if (opModeIsActive()) {
            timer.reset();
            while (opModeIsActive() && timer.seconds() < 1.0) {
                FL.setPower(0.5);
                BL.setPower(0.5);
                FR.setPower(0.5);
                BR.setPower(0.5);
            }

            FL.setPower(0.0);
            BL.setPower(0.0);
            FR.setPower(0.0);
            BR.setPower(0.0);
        }
    }
}
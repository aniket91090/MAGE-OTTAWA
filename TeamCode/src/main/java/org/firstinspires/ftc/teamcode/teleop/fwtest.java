package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.flywheel;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.odometry;
import org.firstinspires.ftc.teamcode.subsystems.outtake;
import org.firstinspires.ftc.teamcode.subsystems.transfer;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config;


@TeleOp(name = "fwtest", group = "test")
public class fwtest extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotorEx FM = hardwareMap.get(DcMotorEx.class, config.flywheel_motor_name);
        FM.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FM.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FM.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        FM.setDirection(config.flywheel_motor_direction);
        VoltageSensor batt = hardwareMap.voltageSensor.iterator().next();
        flywheel ctl = new flywheel();
        double target = 3000.0;
        boolean hold = false;
        double last = System.nanoTime() * 1e-9;

        waitForStart();
        while (opModeIsActive()) {
            double now = System.nanoTime() * 1e-9, dt = now - last; last = now;
            if (gamepad1.a) { hold = true; ctl.reset(); }
            if (gamepad1.b) hold = false;
            if (gamepad1.dpad_up) target += 10;
            if (gamepad1.dpad_down) target -= 10;

            double rpm = FM.getVelocity() * 60.0 / config.flywheel_ppr;
            double pwr = hold ? ctl.update(target, rpm, batt.getVoltage(), dt) : gamepad1.right_trigger;
            FM.setPower(pwr);

            telemetry.addData("mode", hold ? "HOLD" : "MANUAL");
            telemetry.addData("target", target);
            telemetry.addData("rpm", rpm);
            telemetry.addData("pwr", pwr);
            telemetry.addData("volts", batt.getVoltage());
            telemetry.update();
        }
    }
}
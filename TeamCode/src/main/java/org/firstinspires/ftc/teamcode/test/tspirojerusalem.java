package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config;
import org.firstinspires.ftc.teamcode.subsystems.odometry;

@TeleOp(name = "tspriojerusalem", group = "Linear Opmode")
public class tspirojerusalem extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        config.HIVE hive = config.HIVE.BLUE_AUDIENCE;
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class,"outtake_motor");
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        odometry odometry = new odometry(hardwareMap, gamepad1, gamepad2, telemetry);

        waitForStart();
        while (opModeIsActive()){
            odometry.gamepad1_update();
            motor.setPower((gamepad1.right_bumper ? -gamepad1.right_trigger : gamepad1.right_trigger)*(.2));
            double dx = hive.x - odometry.x;
            double dy = hive.y - odometry.y;
            double r2 = Math.max(dx * dx + dy * dy, 1.0);

            double target = wrap180(Math.toDegrees(Math.atan2(dy, dx)) - odometry.h);
            target = Range.clip(target, -config.aim_soft_limit, config.aim_soft_limit);

            double bearingRate = Math.toDegrees((dy * odometry.vx - dx * odometry.vy) / r2);
            double targetVel = bearingRate - odometry.vh;
            if (Math.abs(target) >= config.aim_soft_limit) targetVel = 0.0;

            double cur    = motor.getCurrentPosition() / config.aim_ticks_per_degree;
            double curVel = motor.getVelocity() / config.aim_ticks_per_degree;
            double posE = target - cur;
            double velE = targetVel - curVel;
            double pwr = config.aim_k1 * posE + config.aim_k2 * velE + config.aim_kV * targetVel + (Math.abs(posE) > config.aim_deadband ? Math.signum(posE) * config.aim_kS : 0.0);

            if (Math.abs(posE) < config.aim_deadband && Math.abs(targetVel) < 5.0) {
                pwr = 0.0;
            }

            if (cur >=  config.aim_hard_limit && pwr > 0) {
                pwr = 0.0;
            }
            if (cur <= -config.aim_hard_limit && pwr < 0) {
                pwr = 0.0;
            }

            telemetry.addData("target", target);
            telemetry.addData("cur", cur);
            telemetry.addData("curVel", curVel);
            telemetry.addData("posE", posE);
            telemetry.addData("targetVel", targetVel);
            telemetry.addData("pwr", pwr);
            telemetry.update();
        }
    }

    private static double wrap180(double a) {
        return ((a + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
}

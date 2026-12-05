package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.flower;
import org.firstinspires.ftc.teamcode.subsystems.intake;
import org.firstinspires.ftc.teamcode.subsystems.odometry;
import org.firstinspires.ftc.teamcode.subsystems.outtake;
import org.firstinspires.ftc.teamcode.subsystems.transfer;

public abstract class genericTeleop extends LinearOpMode {
    private final config.AllianceColor alliance;
    private final double startX;
    private final double startY;
    private final double startH;

    protected genericTeleop(config.AllianceColor alliance, double startY, double startX, double startH) {
        this.alliance = alliance;
        this.startX = startX;
        this.startY = startY;
        this.startH = startH;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        config.alliance = alliance;
        config.startingX = startX;
        config.startingY = startY;
        config.startingH = startH;

        odometry odometry = new odometry(hardwareMap, gamepad1, gamepad2, telemetry);
        drivetrain drivetrain = new drivetrain(hardwareMap, gamepad1, gamepad2, telemetry);
        flower flower = new flower(hardwareMap, gamepad1, gamepad2);
        intake intake = new intake(hardwareMap, gamepad1, gamepad2);
        outtake outtake = new outtake(hardwareMap, gamepad1, gamepad2, telemetry);
        transfer transfer = new transfer(hardwareMap, gamepad1, gamepad2);

        waitForStart();

        while (opModeIsActive()) {
            odometry.gamepad1_update();
            drivetrain.gamepad1_drive();
            flower.gamepad1_flower();
            intake.gamepad2_intake();
            outtake.gamepad2_outtake();
            transfer.gamepad2_transfer();
            telemetry.update();
        }
    }
}
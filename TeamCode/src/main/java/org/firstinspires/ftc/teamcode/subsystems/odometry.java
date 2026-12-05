package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config;


public class odometry {
    private GoBildaPinpointDriver odo;
    private final Telemetry telemetry;
    private final ElapsedTime powerTimer;
    public static double freq, x, y, h, hrad, vx, vy, vh, vhrad;
    private final Gamepad gamepad1;
    private final Gamepad gamepad2;

    public odometry(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.odo = hardwareMap.get(GoBildaPinpointDriver.class, config.pinpoint_name);
        this.odo.setOffsets(config.odometry_x_offset, config.odometry_y_offset, config.odometry_distance_unit);
        this.odo.setEncoderResolution(config.odometry_pod_type);
        this.odo.setEncoderDirections(config.x_pod_direction, config.y_pod_direction);
        this.odo.resetPosAndIMU();
        ElapsedTime initTimer = new ElapsedTime();
        while (initTimer.milliseconds() < 1000) {
            this.odo.update();
            if (this.odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                break;
            }
        }
        this.odo.setPosition(new Pose2D(
                config.odometry_distance_unit,
                config.startingX,
                config.startingY,
                config.odometry_angle_unit,
                config.startingH
        ));
        this.powerTimer = new ElapsedTime();
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
    }

    public void gamepad1_update(){
        gamepad_update(gamepad1);
    }
    public void gamepad2_update(){
        gamepad_update(gamepad2);
    }
    public void gamepad_update(Gamepad gamepad) {
        odo.update();
        freq = odo.getFrequency();
        vhrad = odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        vh = odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        h = odo.getHeading(AngleUnit.DEGREES);
        hrad = odo.getHeading(AngleUnit.RADIANS);
        vx = odo.getVelX(config.odometry_distance_unit);
        vy = odo.getVelY(config.odometry_distance_unit);
        x = odo.getPosX(config.odometry_distance_unit);
        y = odo.getPosY(config.odometry_distance_unit);

        telemetry.addData("Current X: ", x);
        telemetry.addData("Current Y: ", y);
        telemetry.addData("Current H: ", h);
        //telemetry.addData("Current Xv: ", vx);
        //telemetry.addData("Current Yv: ", vy);
        //telemetry.addData("Current Hv: ", vh);
        //telemetry.addData("Odometry Frequency: ", freq);
        telemetry.addData("Current V: ", Math.hypot(vy,vx));
        reset_odometry(gamepad);
    }
    public void reset_odometry(Gamepad gamepad) {
        if (gamepad.dpad_up || gamepad.dpad_down || gamepad.dpad_left || gamepad.dpad_right) {
            if ((h > -45.0) && (h < 45.0)) {
                h = 0.0;
            }
            if ((h > 45.0) && (h < 135.0)) {
                h = 90.0;
            }
            if ((h > 135.0) && (h < 180.0)) {
                h = -180.0;
            }
            if ((h > -180.0) && (h < -135.0)) {
                h = -180.0;
            }
            if ((h > -135.0) && (h < -45.0)) {
                h = -90.0;
            }

            hrad = Math.toRadians(h);

            if (gamepad.dpad_up) {
                if ((h == -180.0) || (h == 0.0)) {
                    y = (config.alliance == config.AllianceColor.BLUE) ? config.fieldYsize - (config.bot_width / 2) : (config.bot_width / 2);
                }
                if ((h == -90.0) || (h == 90.0)) {
                    y = (config.alliance == config.AllianceColor.BLUE) ? config.fieldYsize - (config.bot_length / 2) : (config.bot_length / 2);
                }
            }
            if (gamepad.dpad_down) {
                if ((h == -180.0) || (h == 0.0)) {
                    y = (config.alliance == config.AllianceColor.RED) ? config.fieldYsize - (config.bot_width / 2) : (config.bot_width / 2);
                }
                if ((h == -90.0) || (h == 90.0)) {
                    y = (config.alliance == config.AllianceColor.RED) ? config.fieldYsize - (config.bot_length / 2) : (config.bot_length / 2);
                }
            }
            if (gamepad.dpad_right) {
                if ((h == -180.0) || (h == 0.0)) {
                    x = (config.alliance == config.AllianceColor.BLUE) ? config.fieldXsize - (config.bot_length / 2) : (config.bot_length / 2);
                }
                if ((h == -90.0) || (h == 90.0)) {
                    x = (config.alliance == config.AllianceColor.BLUE) ? config.fieldXsize - (config.bot_width / 2) : (config.bot_width / 2);
                }
            }
            if (gamepad.dpad_left) {
                if ((h == -180.0) || (h == 0.0)) {
                    x = (config.alliance == config.AllianceColor.RED) ? config.fieldXsize - (config.bot_length / 2) : (config.bot_length / 2);
                }
                if ((h == -90.0) || (h == 90.0)) {
                    x = (config.alliance == config.AllianceColor.RED) ? config.fieldXsize - (config.bot_width / 2) : (config.bot_width / 2);
                }
            }
            odo.setPosition(new Pose2D(
                    config.odometry_distance_unit,
                    x,
                    y,
                    config.odometry_angle_unit,
                    h
            ));
        }
    }
    public void auto_update() {
        odo.update();
        freq = odo.getFrequency();
        vhrad = odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        vh = odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        h = odo.getHeading(AngleUnit.DEGREES);
        hrad = odo.getHeading(AngleUnit.RADIANS);
        vx = odo.getVelX(config.odometry_distance_unit);
        vy = odo.getVelY(config.odometry_distance_unit);
        x = odo.getPosX(config.odometry_distance_unit);
        y = odo.getPosY(config.odometry_distance_unit);

        telemetry.addData("Current X: ", x);
        telemetry.addData("Current Y: ", y);
        telemetry.addData("Current H: ", h);
        //telemetry.addData("Current Xv: ", vx);
        //telemetry.addData("Current Yv: ", vy);
        //telemetry.addData("Current Hv: ", vh);
        //telemetry.addData("Odometry Frequency: ", freq);
        telemetry.addData("Current V: ", Math.hypot(vy,vx));
    }
}
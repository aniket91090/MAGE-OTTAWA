package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config;

public final class teleopList {
    private teleopList() {}

    @TeleOp(name = "TB 48y, 24x, 0h", group = "Linear Opmode")
    public static class Blue1 extends genericTeleop {
        public Blue1() {
            super(config.AllianceColor.BLUE, 48.0, 24.0, 0.0);
        }
    }

    @TeleOp(name = "TB 24y, 24x, 0h", group = "Linear Opmode")
    public static class Blue2 extends genericTeleop {
        public Blue2() {
            super(config.AllianceColor.BLUE, 24.0, 24.0, 0.0);
        }
    }

    @TeleOp(name = "TR 96y, 24x, 180h", group = "Linear Opmode")
    public static class RedStart1 extends genericTeleop {
        public RedStart1() {
            super(config.AllianceColor.RED, 96.0, 24.0,180.0);
        }
    }
    @TeleOp(name = "TR 120y, 24x, 45h", group = "Linear Opmode")
    public static class RedStart2 extends genericTeleop {
        public RedStart2() {
            super(config.AllianceColor.RED, 120.0, 24.0,45.0);
        }
    }
    @TeleOp(name = "TB 0y, 48x, 0h", group = "Linear Opmode")
    public static class BlueStart3 extends genericTeleop {
        public BlueStart3() {
            super(config.AllianceColor.BLUE, 0.0, 48.0, 0.0);
        }
    }
    @TeleOp(name= "corner origin", group="Linear Opmode")
    public static class BlueCornerOrigin extends genericTeleop {
        public BlueCornerOrigin(){
            super(config.AllianceColor.BLUE, config.bot_width/2, config.bot_length/2, 0.0);
        }
    }
}
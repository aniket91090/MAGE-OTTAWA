package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config;

public class transfer {
    public enum TCS { INTAKE, OUTTAKE }

    private final DcMotor TM;
    private static volatile double intake_request, outtake_request;
    private final Gamepad gamepad1, gamepad2;
    public transfer(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2) {
        TM = hardwareMap.get(DcMotor.class, config.transfer_motor_name);

        TM.setDirection(config.transfer_motor_direction);
        TM.setMode(config.transfer_motor_runmode);
        TM.setZeroPowerBehavior(config.motor_zeropowerbehavior);

        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
    }
    public void gamepad1_transfer() {
        if (gamepad1 != null) {
            gamepad_transfer(gamepad1);
        }
    }

    public void gamepad2_transfer() {
        if (gamepad2 != null) {
            gamepad_transfer(gamepad2);
        }
    }
    public void gamepad_transfer(Gamepad gamepad) {
        boolean transferN = gamepad.left_bumper;
        double transferCtrl = gamepad.left_trigger;
        double transferPower = (transferN) ? -transferCtrl : transferCtrl;

        TM.setPower(transferPower*config.transfer_cap);
    }

}
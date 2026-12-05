package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config;

public class intake {
    private final DcMotor IM;
    private final Gamepad gamepad1;
    private final Gamepad gamepad2;
    //private final Servo intakeArmServo;
    private boolean bWasPressed = false;
    private double intakeArmServoPos = 0.0;

    public intake(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2) {
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;

        IM = hardwareMap.get(DcMotor.class, config.intake_motor_name);

        IM.setDirection(config.intake_motor_direction);
        IM.setMode(config.intake_motor_runmode);
        IM.setZeroPowerBehavior(config.motor_zeropowerbehavior);

        //intakeArmServo = hardwareMap.get(Servo.class, config.intake_arm_axon_name);
        intakeArm(true);
    }

    public void gamepad1_intake() {
        if (gamepad1 != null) {
            gamepad_intake(gamepad1);
        }
    }

    public void gamepad2_intake() {
        if (gamepad2 != null) {
            gamepad_intake(gamepad2);
        }
    }

    public void gamepad_intake(Gamepad gamepad) {
        boolean intakeN = gamepad.right_bumper;
        double intakeCtrl = gamepad.right_trigger;
        double intakePower = (intakeN) ? -intakeCtrl : intakeCtrl;

        IM.setPower(intakePower);

        checkB(gamepad);
    }

    public void intakeArm(boolean up) {
        if (up) {
//            intakeArmServo.setPosition(1.0);
        } else {
//            intakeArmServo.setPosition(0.0);
        }
    }

    private void checkB(Gamepad gamepad) {
        boolean bNow = gamepad.b;
        if (bNow && !bWasPressed) {
            intakeArmServoPos = intakeArmServoPos == 0.0 ? 1.0 : 0.0;
//            intakeArmServo.setPosition(intakeArmServoPos);
        }
        bWasPressed = bNow;
    }
}
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config;

public class flower {
    private final Gamepad gamepad1, gamepad2;
    private final CRServo flowerServo1, flowerServo2;
    private final PwmControl pwm1, pwm2;

    private boolean flowerDown = true;
    private boolean lastBumperState = false;
    private boolean isMoving = false;

    private final ElapsedTime moveTimer = new ElapsedTime();
    private static final double UP_TIME_SECONDS = 0.67;   // Full time to pull all the way up

    public flower(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2) {
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;

        flowerServo1 = hardwareMap.get(CRServo.class, config.flower1_axon_name);
        flowerServo2 = hardwareMap.get(CRServo.class, config.flower2_axon_name);

        pwm1 = (PwmControl) flowerServo1;
        pwm2 = (PwmControl) flowerServo2;

        flowerServo1.setDirection(CRServo.Direction.REVERSE);
    }

    public void gamepad1_flower() {
        gamepad_flower(gamepad1);
    }

    public void gamepad2_flower() {
        gamepad_flower(gamepad2);
    }

    public void gamepad_flower(Gamepad gamepad) {
        boolean currentBumper = gamepad.left_bumper;

        if (currentBumper && !lastBumperState && !isMoving) {
            flowerDown = !flowerDown;
            isMoving = true;
            moveTimer.reset();

            if (flowerDown) {
                pwm1.setPwmEnable();
                pwm2.setPwmEnable();
                flowerServo1.setPower(-1.0);
                flowerServo2.setPower(-1.0);
            } else {
                pwm1.setPwmEnable();
                pwm2.setPwmEnable();
                flowerServo1.setPower(1.0);
                flowerServo2.setPower(1.0);
            }
        }
        lastBumperState = currentBumper;

        if (isMoving) {
            if (!flowerDown && moveTimer.seconds() >= config.flowerUpTime) {
                flowerServo1.setPower(0.0);
                flowerServo2.setPower(0.0);
                isMoving = false;
            } else if (flowerDown && moveTimer.seconds() >= config.flowerDownTime) {
                isMoving = false;
                flowerServo1.setPower(0.0);
                flowerServo2.setPower(0.0);
            }
        }
    }
}

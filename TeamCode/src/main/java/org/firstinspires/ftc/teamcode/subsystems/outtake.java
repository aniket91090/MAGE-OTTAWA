package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config;

public class outtake {
    private final DcMotorEx FM, AM;
    private final Gamepad gamepad1;
    private final Gamepad gamepad2;
    private final Telemetry telemetry;
    private volatile config.HIVE targetHive;
    private boolean lastA;
    private boolean shooting = false;
    //private AnalogInput angleFeedback, releaseFeedback;
    private final ElapsedTime powerTimer;
    private final Servo ballStopperServo;
    private final VoltageSensor voltageSensor;
    private final flywheel fwCtl = new flywheel();
    public boolean fwReady = false;
    private static double manualrpm = config.targetRPM;
    private enum QUADRANT { //(minY maxY minX maxX)
        I(0.0, config.fieldYsize / 2, config.fieldXsize / 2, config.fieldXsize),
        II(config.fieldYsize / 2, config.fieldYsize, config.fieldXsize / 2, config.fieldXsize),
        III(config.fieldYsize / 2, config.fieldYsize, 0.0, config.fieldXsize / 2),
        IV(0.0, config.fieldYsize / 2, 0.0, config.fieldXsize / 2);

        public final double minY, maxY, minX, maxX;

        QUADRANT(double minY, double maxY, double minX, double maxX) {
            this.minY = minY;
            this.minX = minX;
            this.maxY = maxY;
            this.maxX = maxX;
        }

        public static QUADRANT find(double Y, double X) {
            if (Y < (config.fieldYsize / 2.0)) {
                if (X > (config.fieldXsize / 2.0)) {
                    return I;
                }
                if (X < (config.fieldXsize / 2.0)) {
                    return IV;
                }
                return I;
            }
            if (Y > (config.fieldYsize / 2.0)) {
                if (X > (config.fieldXsize / 2.0)) {
                    return II;
                }
                if (X < (config.fieldXsize / 2.0)) {
                    return III;
                }
                return II;
            }
            return III;
        }

        public static QUADRANT adjacent(QUADRANT quadrant) {
            switch (quadrant) {
                case I: {
                    return II;
                }
                case II: {
                    return I;
                }
                case III: {
                    return IV;
                }
                case IV: {
                    return III;
                }
            }
            return IV;
        }
    } //minY maxY minX maxX

    private double angleTarget, aimTarget;

    public outtake(HardwareMap hardwareMap, Gamepad gamepad1, Gamepad gamepad2, Telemetry telemetry) {
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        this.telemetry = telemetry;

        FM = hardwareMap.get(DcMotorEx.class, config.flywheel_motor_name);
        AM = hardwareMap.get(DcMotorEx.class, config.aim_motor_name);

        FM.setDirection(config.flywheel_motor_direction);
        AM.setDirection(config.aim_motor_direction);

        if (config.flywheel_motor_runmode == DcMotor.RunMode.RUN_USING_ENCODER) {
            FM.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        if (config.aim_motor_runmode == DcMotor.RunMode.RUN_USING_ENCODER) {
            AM.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        FM.setMode(config.flywheel_motor_runmode);
        AM.setMode(config.aim_motor_runmode);

        FM.setZeroPowerBehavior(config.flywheel_motor_zeropowerbehavior);
        AM.setZeroPowerBehavior(config.aim_motor_zeropowerbehavior);

        targetHive = (config.alliance == config.AllianceColor.BLUE) ? config.HIVE.BLUE_SCORING : config.HIVE.RED_AUDIENCE;

        ballStopperServo = hardwareMap.get(Servo.class, config.ball_stopper_axon_name);

        //angleFeedback = hardwareMap.get(AnalogInput.class, config.angle_axon_feedback_name);
        this.powerTimer = new ElapsedTime();

        //FM.setPIDFCoefficients(config.flywheel_motor_runmode, new PIDFCoefficients(config.flywheel_P,config.flywheel_I,config.flywheel_D,config.flywheel_F));

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    public void gamepad1_outtake() {
        if (gamepad1 != null) {
            outtake_gamepad(gamepad1);
        }
    }

    public void gamepad2_outtake() {
        if (gamepad2 != null) {
            outtake_gamepad(gamepad2);
        }
    }

    public void outtake_gamepad(Gamepad gamepad) {
        targetHive = findHive(gamepad, targetHive);
        aim_turret(targetHive);
        angle_turret(targetHive);
        accelerate_flywheel(targetHive);

        ballStopper(!gamepad.a);

        lastA = gamepad.a;

        manualRPM(gamepad);
        telemetry.addData("manual rpm: ",manualrpm);
    }

    public void aim_turret(config.HIVE hive) {
        double dx = hive.x - odometry.x;
        double dy = hive.y - odometry.y;
        double r2 = Math.max(dx * dx + dy * dy, 1.0);

        double target = wrap180(Math.toDegrees(Math.atan2(dy, dx)) - odometry.h);
        target = Range.clip(target, -config.aim_soft_limit, config.aim_soft_limit);

        double bearingRate = Math.toDegrees((dy * odometry.vx - dx * odometry.vy) / r2);
        double targetVel = bearingRate - odometry.vh;
        if (Math.abs(target) >= config.aim_soft_limit) targetVel = 0.0;

        double cur    = (AM.getCurrentPosition() / config.aim_ticks_per_degree);
        double curVel = AM.getVelocity() / config.aim_ticks_per_degree;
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
        if (checkDeadzone(odometry.y, odometry.x)){
            pwr = 0.0;
        }
        if (!checkQuadrantRelativity(hive)){
            pwr = 0.0;
        }

        AM.setPower(Range.clip(pwr, -1.0, 1.0));

        telemetry.addData("target", target);
        telemetry.addData("cur", cur);
        telemetry.addData("posE", posE);
        telemetry.addData("targetVel", targetVel);
        telemetry.addData("pwr", pwr);
    }

    public void angle_turret(config.HIVE hive) {

    }

    private double fwFiltered = 0.0, fwIntegral = 0.0, fwLastTime = 0.0;
    private void fw_reset() {
        fwIntegral = 0.0;
        fwFiltered = 0.0;
        fwReady = false;
    }

    public void accelerate_flywheel(config.HIVE hive) {
        accelerate_flywheel(hive, manualrpm);
    }

    // AUTO: current flywheel rpm for "ready to shoot" checks
    public double flywheelRPM() {
        return FM.getVelocity() * 60.0 / config.flywheel_ppr;
    }

    // AUTO: cut flywheel + turret
    public void stopOuttake() {
        FM.setPower(0.0);
        AM.setPower(0.0);
    }

    public void accelerate_flywheel(config.HIVE hive, double targetRPM) {
        boolean shouldAccelerate = checkQuadrantRelativity(hive);

        telemetry.addData("shouldAccel: ",shouldAccelerate);
        telemetry.addData("hive: ",hive);
        telemetry.addData("hiveY: ",hive.y);
        telemetry.addData("hiveX: ",hive.x);
        telemetry.addData("hive hypotenuse: ",Math.hypot(hive.x - odometry.x, hive.y - odometry.y));

        //double targetRPM = getTargetRPM(hive);

        double targetTicks = (targetRPM * config.flywheel_ppr) / 60.0;

        if (shouldAccelerate) {
            fwCtl.reset();
            fwLastTime = System.nanoTime() * 1e-9;
            double now = System.nanoTime() * 1e-9, dt = now - fwLastTime; fwLastTime = now;

            double raw = FM.getVelocity() * 60.0 / config.flywheel_ppr;
            double pwr = fwCtl.update(targetRPM, raw, voltageSensor.getVoltage(), dt);
            FM.setPower(pwr);

            telemetry.addData("fw rpm", fwCtl.rpm());
            telemetry.addData("fw pwr", pwr);
            telemetry.addData("target rpm",targetRPM);
        }

        if ((!shouldAccelerate) || checkDeadzone(odometry.y, odometry.x)) {
            FM.setPower(0.0);
        }
    }

    public static config.HIVE findHive(Gamepad gamepad, config.HIVE chive) {
        if (gamepad.dpad_left){
            chive = (config.alliance == config.AllianceColor.BLUE) ? config.HIVE.BLUE_AUDIENCE : config.HIVE.RED_SCORING;
        }
        if (gamepad.dpad_right){
            chive = (config.alliance == config.AllianceColor.BLUE) ? config.HIVE.BLUE_SCORING : config.HIVE.RED_AUDIENCE;
        }
        return chive;
    }

    public void ballStopper(boolean stop) {
        if (!stop) {
            ballStopperServo.setPosition(0.0);
        } else {
            ballStopperServo.setPosition(1.0);
        }
    }

    private static double wrap180(double a) {
        return ((a + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }
    private static boolean checkDeadzone(double Y, double X){
        return (Y < config.deadzoneMaxY)
                && (Y > config.deadzoneMinY)
                && (X < config.deadzoneMaxX)
                && (X > config.deadzoneMinX);
    }

    private boolean checkQuadrantRelativity(config.HIVE hive){
        QUADRANT botQ = QUADRANT.find(odometry.y, odometry.x);
        QUADRANT hiveQ = QUADRANT.find(hive.y, hive.x);
        QUADRANT hiveA = QUADRANT.adjacent(hiveQ);
        telemetry.addData("BotQ: ",botQ);
        telemetry.addData("HiveQ: ",hiveQ);
        telemetry.addData("HiveA: ",hiveA);
        return (botQ == hiveQ) || (botQ == hiveA);
    }

    private static double getTargetRPM2(config.HIVE targetHive) {
        double targetY = targetHive.y;
        double targetX = targetHive.x;

        double dx = targetX - odometry.x;
        double dy = targetY - odometry.y;
        double horizontalDist = Math.hypot(dx, dy) + config.shooter_offset;

        double targetRPM = calcRPMForHeight(horizontalDist, config.target_height);

        return targetRPM;
    }

    private static double calcRPMForHeight(double distance, double goalHeight) {
        double deltaH = goalHeight - config.exit_center;
        double heightMargin = (distance * Math.tan(config.launch_angle_rad)) - deltaH;

        if (heightMargin <= 0) {
            return 0.0;
        }

        double cosAlpha = Math.cos(config.launch_angle_rad);
        double numerator = config.gravity * distance * distance;
        double denominator = 2.0 * cosAlpha * cosAlpha * heightMargin;

        double exitVelocity = Math.sqrt(numerator / denominator);
        double rawRPM = (exitVelocity * 60.0) / (Math.PI * config.rhino_diameter * config.transfer_efficiency);

        return Math.max(0.0, Math.min(6000.0, rawRPM));
    }
    private static void manualRPM(Gamepad gamepad){
        if (gamepad.dpad_up){
            manualrpm += 5.0;
        }
        if (gamepad.dpad_down){
            manualrpm = Range.clip(manualrpm-5.0, 0.0, manualrpm);
        }
    }
    private static double[] X, Y, M;
    private static void build() {
        double[][] p = config.RPMPoints.clone();
        java.util.Arrays.sort(p, (a, b) -> Double.compare(a[0], b[0]));
        int n = p.length;
        X = new double[n]; Y = new double[n]; M = new double[n];
        for (int i = 0; i < n; i++) { X[i] = p[i][0]; Y[i] = p[i][1]; }
        if (n < 2) return;

        double[] h = new double[n - 1], s = new double[n - 1];
        for (int i = 0; i < n - 1; i++) { h[i] = X[i+1] - X[i]; s[i] = (Y[i+1] - Y[i]) / h[i]; }

        M[0] = s[0];
        M[n-1] = s[n-2];
        for (int i = 1; i < n - 1; i++) {
            if (s[i-1] * s[i] <= 0) { M[i] = 0; continue; }
            double w1 = 2*h[i] + h[i-1], w2 = h[i] + 2*h[i-1];
            M[i] = (w1 + w2) / (w1 / s[i-1] + w2 / s[i]);
        }
    }

    private static double getTargetRPM(config.HIVE hive) {
        if (X == null) build();
        double d = Math.hypot(hive.x - odometry.x, hive.y - odometry.y);
        int n = X.length;
        if (d <= X[0]) return Y[0];
        if (d >= X[n-1]) return Y[n-1];

        int i = 0;
        while (d > X[i+1]) i++;
        double h = X[i+1] - X[i], t = (d - X[i]) / h;
        double t2 = t*t, t3 = t2*t;
        return (2*t3 - 3*t2 + 1) * Y[i]
                + (t3 - 2*t2 + t) * h * M[i]
                + (-2*t3 + 3*t2) * Y[i+1]
                + (t3 - t2) * h * M[i+1];
    }
}
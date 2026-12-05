package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config;

public class flywheel {
    private double integral = 0.0, filtered = 0.0;
    private boolean first = true;

    public void reset() { integral = 0.0; first = true; }
    public double rpm() { return filtered; }

    public double update(double target, double rawRpm, double volts, double dt) {
        dt = Math.min(Math.max(dt, 1e-3), 0.1);
        if (first) { filtered = rawRpm; first = false; }
        filtered += config.flywheel_filter_alpha * (rawRpm - filtered);

        double err = target - filtered;
        double vScale = config.voltageCompBase / Math.max(volts, 9.0);
        double ff = (config.flywheel_kS + config.flywheel_kV * target) * vScale;

        if (Math.abs(err) < config.flywheel_i_zone) {
            integral += config.flywheel_kI * err * dt;
            integral = Range.clip(integral, -config.flywheel_i_max, config.flywheel_i_max);
        } else {
            integral *= 0.98;
        }

        double pwr;
        if (err >  config.flywheel_boost_threshold) pwr = 1.0;
        else if (err < -config.flywheel_boost_threshold) pwr = 0.0;
        else pwr = ff + config.flywheel_kP * err + integral;

        return Range.clip(pwr, 0.0, 1.0);
    }
}
package org.firstinspires.ftc.teamcode.util;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class PIDController {
    public static boolean flipKp = false;

    private double kp; // Proportional gain
    private double ki; // Integral gain
    private double kd; // Derivative gain
    private double kf; // Feedforward
    private double kv; // velocity
    private double target; // Setpoint
    private double integral; // Integral term accumulation
    private double previousError; // Previous error value
    private double filteredDerivative = 0.0;
    private static final double DERIVATIVE_FILTER = 0.2; // 0.1 = smoother, 0.3 = faster
    public PIDController(double kp, double ki, double kd, double kf) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.kv = -1;
        this.target = 0.0;
        this.integral = 0.0;
        this.previousError = 0.0;
    }

    public PIDController(double kp, double ki, double kd, double kf, double kv) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.kv = kv;
        this.target = 0.0;
        this.integral = 0.0;
        this.previousError = 0.0;
    }

    private final double maxIntegralOutput = 0.25; // Caps (ki * integral) to ±0.25 power

    public void setTarget(double newTarget) {
        // If the target jumped across the ±180° seam, clear windup and prevent derivative kick
        if (Math.abs(newTarget - this.target) > 180.0) {
            this.integral = 0.0;
            this.previousError = 0.0;
        }
        this.target = newTarget;
    }

    public void setConstants(double kp, double ki, double kd, double kf) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.kv = -1;
    }

    public void setConstants(double kp, double ki, double kd, double kf, double kv) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.kv = kv;
    }

    public double getTarget() {
        return target;
    }

    public void reset() {
        integral = 0.0;
        previousError = 0.0;
    }

    public double calculateOutput(double currentValue, double deltaTime) {
        double error = target - currentValue;

        if (deltaTime >= 0.5 || deltaTime <= 0) deltaTime = 0.001;

        // Proportional term
        double proportionalTerm = kp * error;

        // Integral term
        integral += error * deltaTime;
        if (ki > 0) {
            double maxIntegral = maxIntegralOutput / ki;
            integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
        }
        double integralTerm = ki * integral;

        // Derivative term
        double rawDerivative = (error - previousError) / deltaTime;
        filteredDerivative += DERIVATIVE_FILTER * (rawDerivative - filteredDerivative);
        double derivativeTerm = kd * filteredDerivative;

        // Feedforward term
        double feedforwardTerm = 0;
        if (currentValue - target < 0) {
            feedforwardTerm = kf;
        } else if (currentValue - target > 0) {
            feedforwardTerm = -kf;
        }
        if (flipKp) feedforwardTerm *= -1;

        // Velocity term
        double velocityTerm = 0;
        if (kv != -1) {
            velocityTerm = kv * target;
        }

        // Calculate the output value
        double output = proportionalTerm + integralTerm + derivativeTerm + feedforwardTerm + velocityTerm;

        // Update previous error value
        previousError = error;

        return output;
    }


}
package org.firstinspires.ftc.teamcode.Util.PIDFController;

import com.qualcomm.robotcore.util.ElapsedTime;

public class VelocityController {

    // Current State and EndState
    ControllerStates state;

    // Motor Coefficients
    Coefficients.VelocityCoefficients coefficients;

    // create ElapsedTime
    ElapsedTime timer = new ElapsedTime();

    // All variables for calculating out
    double reference;
    double integralSum = 0.0;
    double lastError = 0.0;
    double velocity;
    double error;
    double derivative;
    double target;
    double endErrorValue;
    double maxPower = 1.0;
    double minPower = 0.01;
    double out;

    boolean finished;

    // Controller constructor class
    public VelocityController(Coefficients.VelocityCoefficients coefficients, double endErrorValue) {
        state = ControllerStates.STOP;

        this.coefficients = coefficients;
        this.endErrorValue = endErrorValue;
    }

    // Set the target position
    public void setTargetRPM(double target) {
        this.target = target;
        this.reference = (target * coefficients.ticksPerRev) / 60;
    }

    // Returns the Target
    public double getTargetRPM() { return target; }

    // Return Current RPM
    public double getCurrentRPM() { return (velocity * 60) / coefficients.ticksPerRev; }

    // Set the controller state
    public void setState(ControllerStates state) { this.state = state; }

    // Will return the current state of the controller
    public ControllerStates getState() { return state; }

    // Will return the needed motor power
    public double getOut() { return out; }

    // Will return the controllers finished value;
    public boolean isFinished() { return finished; }

    // Will return the controllers reference
    public double getReference() { return reference; }

    // Set the Controller Coefficients
    public void setCoefficients(Coefficients.VelocityCoefficients coefficients) { this.coefficients = coefficients; }

    // Will return the controller current coefficients
    public Coefficients.VelocityCoefficients getCoefficients() { return coefficients; }

    public void setMaxPower(double power) { this.maxPower = power; };

    // runController Loop
    public void update(double velocity) {

        // Set encoderPosition
        this.velocity = velocity;

        if (velocity < reference + endErrorValue && velocity > reference - endErrorValue) {
            finished = true;
        }

        // switch state
        switch (state) {
            // The Controller rus to the set position
            case RUN:
                calculate();
                break;

            // The Motor Power (out) is set to zero
            // The controller stops until its state is changed
            case STOP:
                out = 0;
                break;
        }
    }

    // Calculates out
    private void calculate() {

        // calculate the error
        error = reference - velocity;

        // rate of change of the error
        derivative = (error - lastError) / timer.seconds();

        // sum of all error over time
        integralSum = integralSum + (error * timer.seconds());

        // calculate the motor power
        out += (coefficients.p * error) + (coefficients.i * integralSum) + (coefficients.d * derivative);
        if (out < minPower) out=0; else out = Math.min(out, maxPower);

        // save error
        lastError = error;

        // reset timer
        timer.reset();
    }
}

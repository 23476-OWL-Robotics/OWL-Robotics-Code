package org.firstinspires.ftc.teamcode.Util.PIDFController;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PositionController {

    // Current State and EndState
    ControllerStates state;

    // Motor Coefficients
    Coefficients.PositionCoefficients coefficients;

    // create ElapsedTime
    ElapsedTime timer = new ElapsedTime();

    // All variables for calculating out
    double reference;
    double integralSum = 0.0;
    double lastError = 0.0;
    double encoderPosition;
    double error;
    double derivative;
    double feedForward;
    double target;
    double endErrorValue;
    double maxPower = 1.0;
    double out;

    boolean finished;

    // Controller constructor class
    public PositionController(Coefficients.PositionCoefficients coefficients, double endErrorValue) {
        state = ControllerStates.STOP;

        this.coefficients = coefficients;
        this.endErrorValue = endErrorValue;
    }

    // Set the target position
    public void setTargetPosition(double target) {
        this.target = target;
        this.reference = target / coefficients.conversionUnit;
        finished = false;
    }

    // Returns the Target
    public double getTargetPosition() { return target; }

    public double getCurrentPosition() {
        return encoderPosition * coefficients.conversionUnit;
    }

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
    public void setCoefficients(Coefficients.PositionCoefficients coefficients) { this.coefficients = coefficients; }

    // Will return the controller current coefficients
    public Coefficients.PositionCoefficients getCoefficients() { return coefficients; }

    public void setMaxPower(double power) { this.maxPower = power; };

    // runController Loop
    public void update(double encoderPosition) {

        // Set encoderPosition
        this.encoderPosition = encoderPosition;

        if (encoderPosition < reference + endErrorValue && encoderPosition > reference - endErrorValue) {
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
        error = reference - encoderPosition;

        // rate of change of the error
        derivative = (error - lastError) / timer.seconds();

        // sum of all error over time
        integralSum = integralSum + (error * timer.seconds());

        // feedForward
        feedForward = Math.cos(Math.toRadians(reference));

        // calculate the motor power
        out = (coefficients.p * error) + (coefficients.i * integralSum) + (coefficients.d * derivative) + (coefficients.f * feedForward);
        out = Math.min(out, maxPower);

        // save error
        lastError = error;

        // reset timer
        timer.reset();
    }
}

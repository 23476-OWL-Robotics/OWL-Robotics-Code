package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Util.PIDFController.Coefficients;
import org.firstinspires.ftc.teamcode.Util.PIDFController.ControllerStates;
import org.firstinspires.ftc.teamcode.Util.PIDFController.PositionController;
import org.firstinspires.ftc.teamcode.Util.PIDFController.VelocityController;
import org.firstinspires.ftc.teamcode.Util.Utilities;
import org.opencv.core.Point;

public class Launcher {

    public enum LauncherState {
        STOP,
        IDLE,
        ACTIVE
    }

    HardwareMap hardwareMap;

    DcMotorEx launcherMotor;
    DcMotorEx rotationMotor;

    Servo leftLauncherServo;
    Servo rightLauncherServo;

    LauncherState state;

    PositionController pController;
    VelocityController vController;

    Pose robotPose;

    double rotationAngle; // In Degrees
    double launchVelocity; // In in/sec
    double launchAngle; // In Degrees
    double launchMotorRPM;
    double angleServoPosition;
    double theta;

    boolean inLaunchArea;
    boolean updateNeeded;
    boolean isReady;

    // Global Constants
    final double ServoAngleConversion = 0.062142857;
    final double WheelDiameter = 2.8346;
    final double GravityConstant = 386.2205; // in/sec

    final double LauncherIdleSpeed = 2500;
    final double ServoZero = 0.08;
    final double ServoMax = 0.95;
    final double LeftServoOffset = 0.05;
    final double RotationEndErrorValue = 20;
    final double LauncherEndErrorValue = 100;

    final double MaxRotationAngle = 75;
    final double MinRotationAngle = -75;

    public Launcher(OpMode o) {

        hardwareMap = o.hardwareMap;

        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcherMotor");
        rotationMotor = hardwareMap.get(DcMotorEx.class, "launcherRotationMotor");

        launcherMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        rotationMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rotationMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rotationMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        leftLauncherServo = hardwareMap.get(Servo.class, "leftLauncherServo");
        rightLauncherServo = hardwareMap.get(Servo.class, "rightLauncherServo");

        leftLauncherServo.setDirection(Servo.Direction.REVERSE);
        rightLauncherServo.setDirection(Servo.Direction.FORWARD);

        Utilities.Set_PWM_Range(leftLauncherServo, new PwmControl.PwmRange(500, 2000));
        Utilities.Set_PWM_Range(rightLauncherServo, new PwmControl.PwmRange(500, 2500));

        pController = new PositionController(new Coefficients.PositionCoefficients.LauncherRotationMotorCoefficients(), RotationEndErrorValue);
        pController.setMaxPower(0.9);
        vController = new VelocityController(new Coefficients.VelocityCoefficients.LauncherMotorCoefficients(), LauncherEndErrorValue);
    }

    public void Init(Pose robotPose) {
        this.robotPose = robotPose;
        state = LauncherState.STOP;
        updateNeeded = true;
        isReady = false;
        Update(robotPose);
    }

    public void Update(Pose robotPose) {

        if (!updateNeeded && pController.isFinished() && vController.isFinished()) return;

        this.robotPose = robotPose;

        switch (state) {
            case STOP:
                LauncherStop();
                break;
            case  IDLE:
                LauncherIdle();
                break;
            case ACTIVE:
                LauncherActive();
                break;
        }

        pController.update(rotationMotor.getCurrentPosition());
        vController.update(launcherMotor.getVelocity());

        rotationMotor.setPower(pController.getOut());
        launcherMotor.setPower(vController.getOut());
    }

    public void SetLauncherState(LauncherState s) {
        pController.setState(ControllerStates.RUN);
        vController.setState(ControllerStates.RUN);

        state = s;
        updateNeeded = true;
        isReady = false;
    }
    public LauncherState GetLauncherState() { return state; }

    public boolean IsReady() {
        isReady = inLaunchArea && pController.isFinished() && vController.isFinished();
        return isReady;
    }

    public void Telemetry(Telemetry telemetry) {
        telemetry.addLine("---Launch Info---");
        telemetry.addData("Within Launch Area", inLaunchArea);
        telemetry.addData("Is Ready", IsReady());
        telemetry.addData("Launch Velocity", launchVelocity);
        telemetry.addData("Launch Angle", launchAngle);
        telemetry.addData("Launch Angle Theta", theta);
        telemetry.addData("Rotation Angle", rotationAngle);
        telemetry.addLine("---Motor Info---");
        telemetry.addData("Target RPM", launchMotorRPM);
        telemetry.addData("Current RPM", vController.getCurrentRPM());
        telemetry.addData("Current Velocity", launcherMotor.getVelocity());
        telemetry.addData("Controller Finished", vController.isFinished());
        telemetry.addLine("---Rotation Info---");
        telemetry.addData("Target Angle", rotationAngle);
        telemetry.addData("Current Angle", pController.getCurrentPosition());
        telemetry.addData("Controller Finished", pController.isFinished());
    }

    private void LauncherStop() {
        pController.setState(ControllerStates.STOP);
        vController.setState(ControllerStates.STOP);

        setLaunchServoPositions(ServoZero);

        updateNeeded = false;
        isReady = false;
    }
    private void LauncherIdle() {
        pController.setTargetPosition(0);
        vController.setTargetRPM(0);

        pController.setState(ControllerStates.RUN);
        vController.setState(ControllerStates.RUN);

        setLaunchServoPositions(ServoZero);

        updateNeeded = true;
        isReady = false;
    }
    private void LauncherActive() {

        // If we are not within a launch area, return
        inLaunchArea = WithinLaunchArea();
        if (!inLaunchArea) {
            LauncherIdle();
            vController.setTargetRPM(LauncherIdleSpeed);
            updateNeeded = true;
            return;
        }

        // Otherwise, run the calculations for launch values
        CalculateRotation();
        CalculateVelocityAndAngle();

        launchMotorRPM = (2 * launchVelocity * 60) / (Math.PI * WheelDiameter);
        angleServoPosition = (launchAngle * ServoAngleConversion);

        if (angleServoPosition > ServoMax) angleServoPosition = ServoMax;
        if (angleServoPosition < ServoZero) angleServoPosition = ServoZero;

        pController.setState(ControllerStates.RUN);
        pController.setTargetPosition(rotationAngle);

        vController.setState(ControllerStates.RUN);
        vController.setTargetRPM(launchMotorRPM);

        setLaunchServoPositions(angleServoPosition);

        updateNeeded = true;
    }

    private void setLaunchServoPositions(double p) {
        leftLauncherServo.setPosition(p + LeftServoOffset);
        rightLauncherServo.setPosition(p);
    }

    private boolean WithinLaunchArea() {

        switch (Utilities.TeamColor) {
            case RED: {
                if (Utilities.Point_Within_Polygon(robotPose, Utilities.RedNorthLaunchArea)) {
                    Utilities.Zone = Utilities.LaunchZone.NORTH;
                    return true;
                }
                if (Utilities.Point_Within_Polygon(robotPose, Utilities.RedSouthLaunchArea)) {
                    Utilities.Zone = Utilities.LaunchZone.SOUTH;
                    return true;
                }
            } break;
            case BLUE: {
                if (Utilities.Point_Within_Polygon(robotPose, Utilities.BlueNorthLaunchArea)) {
                    Utilities.Zone = Utilities.LaunchZone.NORTH;
                    return true;
                }
                if (Utilities.Point_Within_Polygon(robotPose, Utilities.BlueSouthLaunchArea)) {
                    Utilities.Zone = Utilities.LaunchZone.SOUTH;
                    return true;
                }
            } break;
        }

        return false;
    }

    private void CalculateRotation() {
        Point bucket = Utilities.GetCurrentBucketLocation();

        // Rotation angle;
        double a = 0;

        // Robot distance from goal
        double x, y;
        x = robotPose.x() - bucket.x;
        y = robotPose.y() - bucket.y;

        // Find theta using atan trig math
        double theta = Math.toDegrees(Math.atan(x / y));

        // Adjust the robot angle to be between -180 and 180
        double robotAngle = Math.toDegrees(robotPose.heading());

        // Set a based on the zone that the robot is in
        switch (Utilities.Zone) {
            case NORTH: {
                a = theta + (robotAngle - 270);
            } break;
            case SOUTH: {
                a = theta + (robotAngle - 90);
            } break;
        }

        this.theta = theta;

        if (a > MaxRotationAngle) a = MaxRotationAngle;
        if (a < MinRotationAngle) a = MinRotationAngle;

        rotationAngle = a;
    }

    private void CalculateVelocityAndAngle() {

        // First we calculate the velocity

        // Find the distance from the robot to the goal
        double x = Math.abs(robotPose.x() - Utilities.GetCurrentBucketLocation().x);
        double y = Math.abs(robotPose.y() - Utilities.GetCurrentBucketLocation().y);

        double distance = Math.sqrt(Math.pow(x, 2) + Math.pow(y ,2));

        // Use the distance to calculate the optimal velocity
        double v = (((double) 1 /384) * Math.pow(distance, 2)) + (((double) 3/8) * distance) + 188;

        // Next we use the velocity to find the launch angle
        // This is a complex formula, but it is quite similar to a quadratic equation, but with some calculus involved
        double rad = Math.pow(v, 4) - ( GravityConstant * ( (GravityConstant * Math.pow(distance, 2)) + (2 * Utilities.BucketHeight * Math.pow(v, 2)) ) );
        double quad = (Math.pow(v, 2) + Math.sqrt(rad)) / (GravityConstant * distance);

        // 75 is the launchers min angle, the atan finds the absolute angle, so we need to subtract the min angle to get the wanted angle
        double a = 75 - (Math.atan(quad) * (180 / Math.PI));

        // Set the Global Variables to the found values
        launchVelocity = v - 10;
        launchAngle = a;

        if (Double.isNaN(launchAngle)) launchAngle = 0;
        if (Double.isNaN(launchAngle)) launchVelocity = LauncherIdleSpeed;
    }
}

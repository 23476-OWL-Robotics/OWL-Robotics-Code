package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import android.util.Size;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.Util.PIDFController.Coefficients;
import org.firstinspires.ftc.teamcode.Util.PIDFController.ControllerStates;
import org.firstinspires.ftc.teamcode.Util.PIDFController.PositionController;
import org.firstinspires.ftc.teamcode.Util.PIDFController.VelocityController;
import org.firstinspires.ftc.teamcode.Util.Utilities;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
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

    Servo leftLaunchAngleServo;
    Servo rightLaunchAngleServo;

    LauncherState state;

    PositionController pController;
    VelocityController vController;

    VisionPortal portal;
    AprilTagProcessor processor;

    Pose robotPose;

    double rotationAngle;
    boolean updateNeeded;

    final double LauncherIdleSpeed = 1000; // ToDo: Set Optimal Motor Idle Speed
    final double ServoZero = 0.08;
    final double ServoMax = 0.95;
    final double LeftServoOffset = 0.05;
    final double RotationEndErrorValue = 20;
    final double LauncherEndErrorValue = 50;

    final double MaxRotationAngle = 70;
    final double MinRotationAngle = -70;

    public Launcher(OpMode o) {

        hardwareMap = o.hardwareMap;

        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcherMotor");
        rotationMotor = hardwareMap.get(DcMotorEx.class, "launcherRotationMotor");

        launcherMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        rotationMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        leftLaunchAngleServo = hardwareMap.get(Servo.class, "leftLaunchAngleServo");
        rightLaunchAngleServo = hardwareMap.get(Servo.class, "rightLaunchAngleServo");

        Utilities.Set_PWM_Range(leftLaunchAngleServo, new PwmControl.PwmRange(500, 2500));
        Utilities.Set_PWM_Range(rightLaunchAngleServo, new PwmControl.PwmRange(500, 2500));

        pController = new PositionController(new Coefficients.PositionCoefficients.LauncherRotationMotorCoefficients(), RotationEndErrorValue);
        vController = new VelocityController(new Coefficients.VelocityCoefficients.LauncherMotorCoefficients(), LauncherEndErrorValue);

        processor = new AprilTagProcessor.Builder()
                .build();

        portal = new VisionPortal.Builder()
                .addProcessor(processor)
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(640, 480))
                .build();

    }

    public void Init(Pose robotPose) {
        this.robotPose = robotPose;
        state = LauncherState.STOP;
        updateNeeded = true;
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
    }
    public LauncherState GetLauncherState() { return state; }

    private void LauncherStop() {
        pController.setState(ControllerStates.STOP);
        vController.setState(ControllerStates.STOP);

        leftLaunchAngleServo.setPosition(ServoZero);
        rightLaunchAngleServo.setPosition(ServoZero);

        updateNeeded = false;
    }
    private void LauncherIdle() {
        pController.setTargetPosition(0);
        vController.setTargetRPM(LauncherIdleSpeed);

        leftLaunchAngleServo.setPosition(ServoZero);
        rightLaunchAngleServo.setPosition(ServoZero);

        updateNeeded = false;
    }
    private void LauncherActive() {

        if (!WithinLaunchArea()) {
            LauncherIdle();
            updateNeeded = true;
            return;
        }

        CalculateRotation();
        CalculateVelocityAndAngle();

        updateNeeded = true;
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
                    Utilities.Zone = Utilities.LaunchZone.SOUTH;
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
        double theta = Math.toDegrees(Math.atan(y / x));

        // Adjust the robot angle to be between -180 and 180
        double robotAngle = Math.toDegrees(robotPose.heading());
        if (robotAngle > 180) {robotAngle =  robotAngle - 360; };

        // Set a based on the zone that the robot is in
        switch (Utilities.Zone) {
            case NORTH: {
                a = theta - (robotAngle - 180);
            } break;
            case SOUTH: {
                a = theta - robotAngle;
            } break;
        }

        if (a > MaxRotationAngle) a = MaxRotationAngle;
        if (a < MinRotationAngle) a = MinRotationAngle;

        rotationAngle = a;
    }

    private void CalculateVelocityAndAngle() {

    }
}

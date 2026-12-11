package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Util.GamepadMappings;

public class Drivetrain {

    IMU imu;

    DcMotorEx frontLeftMotor;
    DcMotorEx backLeftMotor;
    DcMotorEx frontRightMotor;
    DcMotorEx backRightMotor;

    GamepadMappings mappings;

    double imuOffset;

    double heading;
    double x, y, turn;
    double rotX, rotY;
    double slow;

    double frontLeftPower, backLeftPower, frontRightPower, backRightPower;

    final double MinimumSlowSpeed = 0.3;

    public Drivetrain(OpMode o, GamepadMappings m) {

        mappings = m;

        frontLeftMotor = o.hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        backLeftMotor = o.hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        frontRightMotor = o.hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        backRightMotor = o.hardwareMap.get(DcMotorEx.class, "backRightMotor");

        // ToDo: Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = o.hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));
        imu.resetYaw();
    }

    public void Init(double imuOffset) {
        this.imuOffset = imuOffset;
    }

    public void FieldCentric() {

        // Get the current robot heading, with offset
        heading = -imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) + imuOffset;

        // Get current gamepad values
        x = mappings.Drive_Stick_X();
        y = mappings.Drive_Stick_Y();
        turn = mappings.Drive_Stick_Turn();

        // rotateX and rotateY are found from trigonometric functions
        rotX = x * Math.cos(heading / 180 * Math.PI) - y * Math.sin(heading / 180 * Math.PI);
        rotY = x * Math.sin(heading / 180 * Math.PI) + y * Math.cos(heading / 180 * Math.PI);

        // If the driver wants to slow the robot down
        slow = Math.max(MinimumSlowSpeed, 1 - mappings.Drive_Trigger_Slow());

        // Set the motor powers to a combination of rotX, rotY, and turn;
        frontLeftPower = (rotY + rotX) - turn;
        frontRightPower = (rotY - rotX) + turn;
        backLeftPower = (rotY - rotX) - turn;
        backRightPower = (rotY + rotX) + turn;

        // Set the Motor Powers
        backLeftMotor.setPower(backLeftPower * slow);
        backRightMotor.setPower(backRightPower * slow);
        frontLeftMotor.setPower(frontLeftPower * slow);
        frontRightMotor.setPower(frontRightPower * slow);
    }

    public void Telemetry(Telemetry telemetry) {
        telemetry.addLine("---Drivetrain Info---");
        telemetry.addData("X-Stick", x);
        telemetry.addData("Y-Stick", y);
        telemetry.addData("Turn", turn);
    }
}

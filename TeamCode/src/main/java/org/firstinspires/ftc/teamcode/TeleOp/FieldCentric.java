package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class FieldCentric extends OpMode {

    DcMotorEx frontLeftMotor;
    DcMotorEx backLeftMotor;
    DcMotorEx frontRightMotor;
    DcMotorEx backRightMotor;

    IMU imu;

    double heading;
    double x, y, turn;
    double rotX, rotY;
    double slow;

    double frontLeftPower, backLeftPower, frontRightPower, backRightPower;

    @Override
    public void init() {

        frontLeftMotor = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        backLeftMotor = hardwareMap.get(DcMotorEx.class, "backLeftMotor");
        frontRightMotor = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        backRightMotor = hardwareMap.get(DcMotorEx.class, "backRightMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                )
        ));
        imu.resetYaw();
    }

    @Override
    public void loop() {
        heading = -imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        x = gamepad1.left_stick_x;
        y = -gamepad1.left_stick_y;
        turn = gamepad1.right_stick_x;

        // rotateX and rotateY are found from trigonometric functions
        rotX = x * Math.cos(heading / 180 * Math.PI) - y * Math.sin(heading / 180 * Math.PI);
        rotY = x * Math.sin(heading / 180 * Math.PI) + y * Math.cos(heading / 180 * Math.PI);

        // If the driver wants to slow the robot down
        slow = Math.max(0.30, 1 - gamepad1.right_trigger);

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
}

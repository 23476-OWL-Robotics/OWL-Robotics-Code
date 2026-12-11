package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.PIDFController.Coefficients;
import org.firstinspires.ftc.teamcode.Util.PIDFController.ControllerStates;
import org.firstinspires.ftc.teamcode.Util.PIDFController.PositionController;
import org.firstinspires.ftc.teamcode.Util.PIDFController.VelocityController;
import org.firstinspires.ftc.teamcode.Util.Utilities;


@TeleOp(name = "Testing", group = "Testing")
@Configurable
public class Testing extends OpMode {

    private TelemetryManager telemetryM;

    DcMotorEx launcherMotor;
    DcMotorEx launcherRotationMotor;
    DcMotorEx transferMotor;

    VelocityController vController;
    PositionController pController;

    Servo leftLaunchServo;
    Servo rightLaunchServo;

    CRServo frontTransferServo;
    CRServo backTransferServo;

    public static double LaunchRPM = 0.0;
    public static double TransferMotorSpeed = 0.0;
    public static double TransferServoSpeed = 0.0;
    public static double ServoPosition = 0.08;
    public static double LeftServoOffset = 0.05;
    public static double RotationPosition = 0;
    public static ControllerStates VControllerState = ControllerStates.STOP;
    public static ControllerStates PControllerState = ControllerStates.STOP;

    @Override
    public void init() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        launcherMotor = hardwareMap.get(DcMotorEx.class, "launcherMotor");
        launcherRotationMotor = hardwareMap.get(DcMotorEx.class, "launcherRotationMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");

        launcherMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launcherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcherRotationMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        launcherRotationMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcherRotationMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        leftLaunchServo = hardwareMap.get(Servo.class, "leftLauncherServo");
        rightLaunchServo = hardwareMap.get(Servo.class, "rightLauncherServo");
        leftLaunchServo.setDirection(Servo.Direction.REVERSE);

        frontTransferServo = hardwareMap.get(CRServo.class, "frontTransferServo");
        backTransferServo = hardwareMap.get(CRServo.class, "backTransferServo");

        Utilities.Set_PWM_Range(leftLaunchServo, new PwmControl.PwmRange(500, 2000));
        Utilities.Set_PWM_Range(rightLaunchServo, new PwmControl.PwmRange(500, 2500));

        Utilities.Set_PWM_Range(leftLaunchServo, new PwmControl.PwmRange(500, 2500));
        Utilities.Set_PWM_Range(rightLaunchServo, new PwmControl.PwmRange(500, 2500));

        vController = new VelocityController(
                new Coefficients.VelocityCoefficients.LauncherMotorCoefficients(),
                150
        );
        vController.setState(ControllerStates.STOP);

        pController = new PositionController(
                new Coefficients.PositionCoefficients.LauncherRotationMotorCoefficients(),
                10
        );
        pController.setState(ControllerStates.STOP);
    }

    @Override
    public void loop() {

        vController.setTargetRPM(LaunchRPM);
        vController.setState(VControllerState);
        vController.update(launcherMotor.getVelocity());
        launcherMotor.setPower(vController.getOut());

        pController.setTargetPosition(RotationPosition);
        pController.setState(PControllerState);
        pController.update(launcherRotationMotor.getCurrentPosition());
        launcherRotationMotor.setPower(pController.getOut());

        transferMotor.setPower(TransferMotorSpeed);

        frontTransferServo.setPower(TransferServoSpeed);
        backTransferServo.setPower(TransferServoSpeed);

        leftLaunchServo.setPosition(ServoPosition + LeftServoOffset);
        rightLaunchServo.setPosition(ServoPosition);

        telemetry.addData("Launch Motor RPM", vController.getCurrentRPM());
        telemetry.addData("Velocity Controller State", vController.getState());
        telemetry.addData("Velocity Controller Finished", vController.isFinished());
        telemetry.addLine();
        telemetry.addData("Rotation Motor Position", pController.getCurrentPosition());
        telemetry.addData("Position Controller State", pController.getState());
        telemetry.addData("Position Controller Finished", pController.isFinished());


        telemetry = telemetryM.getWrapper();
        telemetryM.update();
        telemetry.update();
    }
}

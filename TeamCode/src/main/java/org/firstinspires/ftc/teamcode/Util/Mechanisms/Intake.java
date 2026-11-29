package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.Utilities;

public class Intake {

    public enum IntakeState {
        FORWARD,
        STOP,
        REVERSE;
    }

    DcMotorEx intakeMotor;

    Servo leftFlowerServo;
    Servo rightFlowerServo;

    IntakeState state;

    final double FlowerArmUp = 0.0; // ToDo: Set Arm Up Value
    final double FlowerArmDown = 0.0; // ToDo: Set Arm Down Value

    final double IntakeRunningSpeed = 1.0; // ToDo: Set Optimal Intake Speed
    final double IntakeStopSpeed = 0.0;
    final double IntakeReverseSpeed = -0.2; // ToDo: Set Optimal Intake Reverse Speed

    public Intake(OpMode o) {

        intakeMotor = o.hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFlowerServo = o.hardwareMap.get(Servo.class, "leftFlowerServo");
        rightFlowerServo = o.hardwareMap.get(Servo.class, "rightFlowerServo");

        // ToDo: Set Servo Directions
        leftFlowerServo.setDirection(Servo.Direction.FORWARD);
        rightFlowerServo.setDirection(Servo.Direction.FORWARD);

        Utilities.Set_PWM_Range(leftFlowerServo, new PwmControl.PwmRange(500, 2500));
        Utilities.Set_PWM_Range(rightFlowerServo, new PwmControl.PwmRange(500, 2500));
    }

    public void Init() {

        SetIntakeState(IntakeState.STOP);
    }

    public void LowerIntakeFlowerArm() {
        leftFlowerServo.setPosition(FlowerArmDown);
        rightFlowerServo.setPosition(FlowerArmDown);
    }
    public void RaiseIntakeFlowerArm() {
        leftFlowerServo.setPosition(FlowerArmUp);
        rightFlowerServo.setPosition(FlowerArmUp);
    }

    public void SetIntakeState(IntakeState s) {

        state = s;

        switch (s) {
            case FORWARD:
                intakeMotor.setPower(IntakeRunningSpeed);
                break;
            case STOP:
                intakeMotor.setPower(IntakeStopSpeed);
                break;
            case REVERSE:
                intakeMotor.setPower(IntakeReverseSpeed);
                break;
        }
    }

    public IntakeState GetIntakeState() { return state; }
    public double GetIntakePower() { return intakeMotor.getPower(); }
}

package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Intake {

    public enum IntakeState {
        FORWARD,
        STOP,
        REVERSE;
    }

    DcMotorEx intakeMotor;

    IntakeState state;

    final double IntakeRunningSpeed = 0.6; // ToDo: Set Optimal Intake Speed
    final double IntakeStopSpeed = 0.0;
    final double IntakeReverseSpeed = -0.5; // ToDo: Set Optimal Intake Reverse Speed

    public Intake(OpMode o) {

        intakeMotor = o.hardwareMap.get(DcMotorEx.class, "intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void Init() {

        SetIntakeState(IntakeState.STOP);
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

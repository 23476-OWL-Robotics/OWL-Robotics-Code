package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Transfer {

    public enum IntakeState {
        FORWARD,
        STOP,
        REVERSE;
    }

    DcMotorEx transferMotor;

    CRServo frontTransferServo;
    CRServo backTransferServo;

    Intake.IntakeState state;

    final double TransferRunningSpeed = 0.8; // ToDo: Set Optimal Intake Speed
    final double TransferStopSpeed = 0.0;
    final double TransferReverseSpeed = -0.5; // ToDo: Set Optimal Intake Reverse Speed

    public Transfer(OpMode o) {

        transferMotor = o.hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void Init() {

        SetTransferState(Intake.IntakeState.STOP);
    }

    public void SetTransferState(Intake.IntakeState s) {

        state = s;

        switch (s) {
            case FORWARD:
                transferMotor.setPower(TransferRunningSpeed);
                break;
            case STOP:
                transferMotor.setPower(TransferStopSpeed);
                break;
            case REVERSE:
                transferMotor.setPower(TransferReverseSpeed);
                break;
        }
    }

    public Intake.IntakeState GetIntakeState() { return state; }
    public double GetIntakePower() { return transferMotor.getPower(); }
}

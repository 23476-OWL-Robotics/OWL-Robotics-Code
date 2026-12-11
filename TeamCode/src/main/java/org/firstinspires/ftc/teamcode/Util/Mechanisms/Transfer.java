package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Util.Utilities;

public class Transfer {

    public enum TransferState {
        INTAKE,
        LAUNCH,
        STOP,
        REVERSE;
    }

    DcMotorEx transferMotor;

    CRServo frontTransferServo;
    CRServo backTransferServo;

    TransferState state;

    final double TransferMotorIntakeSpeed = 0.4;
    final double TransferMotorLaunchSpeed = 0.8;
    final double TransferMotorReverseSpeed = -0.8;

    final double TransferServoIntakeSpeed = -0.5;
    final double TransferServoLaunchSpeed = 1.0;
    final double TransferServoReverseSpeed = -1.0;

    final double TransferStopSpeed = 0.0;

    public Transfer(OpMode o) {

        transferMotor = o.hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontTransferServo = o.hardwareMap.get(CRServo.class, "frontTransferServo");
        backTransferServo = o.hardwareMap.get(CRServo.class, "backTransferServo");

        Utilities.Set_PWM_Range(frontTransferServo, new PwmControl.PwmRange(500, 2500));
        Utilities.Set_PWM_Range(backTransferServo, new PwmControl.PwmRange(500, 2500));
    }

    public void Init() {

        SetTransferState(TransferState.STOP);
    }

    public void SetTransferState(TransferState s) {

        state = s;

        switch (s) {
            case INTAKE: {
                transferMotor.setPower(TransferMotorIntakeSpeed);
                SetServoPower(TransferServoIntakeSpeed);
            } break;
            case LAUNCH: {
                transferMotor.setPower(TransferMotorLaunchSpeed);
                SetServoPower(TransferServoLaunchSpeed);
            } break;
            case REVERSE: {
                transferMotor.setPower(TransferMotorReverseSpeed);
                SetServoPower(TransferServoReverseSpeed);
            } break;
            case STOP: {
                transferMotor.setPower(TransferStopSpeed);
                SetServoPower(TransferStopSpeed);
            }
        }
    }

    public TransferState GetIntakeState() { return state; }

    public void Telemetry(Telemetry telemetry) {
        telemetry.addLine("---Transfer Info---");
        telemetry.addData("Transfer State", state);
        telemetry.addData("Transfer Motor Speed", transferMotor.getPower());
        telemetry.addData("Transfer Servo Speed", frontTransferServo.getPower());
    }

    private void SetServoPower(double p) {
        frontTransferServo.setPower(p);
        backTransferServo.setPower(p);
    }
}

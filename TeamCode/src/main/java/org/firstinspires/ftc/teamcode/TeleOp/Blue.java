package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.GamepadMappings;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Transfer;

@TeleOp
public class Blue extends OpMode {

    public static Pose StartPose = new Pose(0, 0, Math.toRadians(0));

    Drivetrain drivetrain;
    Intake intake;
    Transfer transfer;

    GamepadMappings mappings;

    @Override
    public void init() {
        mappings = new GamepadMappings(this);
        drivetrain = new Drivetrain(this, mappings);
        intake = new Intake(this);
        transfer = new Transfer(this);

        drivetrain.Init(Math.toDegrees(StartPose.heading()));
    }

    @Override
    public void loop() {
        drivetrain.FieldCentric();

        if(gamepad1.dpad_down) {
            intake.SetIntakeState(Intake.IntakeState.FORWARD);
            transfer.SetTransferState(Intake.IntakeState.FORWARD);
        } else if (gamepad1.dpad_up) {
            intake.SetIntakeState(Intake.IntakeState.REVERSE);
            transfer.SetTransferState(Intake.IntakeState.REVERSE);
        } else {
            intake.SetIntakeState(Intake.IntakeState.STOP);
            transfer.SetTransferState(Intake.IntakeState.STOP);
        }

        drivetrain.Telemetry(telemetry);
        telemetry.update();
    }
}

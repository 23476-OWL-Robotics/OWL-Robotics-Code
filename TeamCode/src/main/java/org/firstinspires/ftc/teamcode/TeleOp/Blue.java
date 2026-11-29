package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.GamepadMappings;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Drivetrain;

@TeleOp
public class Blue extends OpMode {

    public static Pose StartPose = new Pose(0, 0, Math.toRadians(90));

    Drivetrain drivetrain;
    GamepadMappings mappings;

    @Override
    public void init() {
        mappings = new GamepadMappings(this);
        drivetrain = new Drivetrain(this, mappings);

        drivetrain.Init(Math.toDegrees(StartPose.heading()));
    }

    @Override
    public void loop() {
        drivetrain.FieldCentric();

        drivetrain.Telemetry(telemetry);
        telemetry.update();
    }
}

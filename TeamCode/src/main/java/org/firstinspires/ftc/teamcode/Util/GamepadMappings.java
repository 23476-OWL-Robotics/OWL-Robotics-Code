package org.firstinspires.ftc.teamcode.Util;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

public class GamepadMappings {

    OpMode opMode;

    public GamepadMappings(OpMode o) {
        this.opMode = o;
    }

    public double Drive_Stick_X() { return opMode.gamepad1.left_stick_x; }
    public double Drive_Stick_Y() { return -opMode.gamepad1.left_stick_y; }
    public double Drive_Stick_Turn() { return -opMode.gamepad1.right_stick_x; }
    public double Drive_Trigger_Slow() { return opMode.gamepad1.right_trigger; };
}

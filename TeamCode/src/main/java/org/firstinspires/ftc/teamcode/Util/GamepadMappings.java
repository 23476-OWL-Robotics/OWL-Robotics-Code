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
    public double Drive_Trigger_Slow() { return opMode.gamepad1.right_trigger; }

    public boolean StateSwapButton() { return opMode.gamepad2.y; }
    public boolean ClearRobotButton() { return opMode.gamepad2.dpad_down; }
    public boolean RobotLaunchButton() { return opMode.gamepad2.a; }
    public boolean StartOpModeButton() { return opMode.gamepad2.start; }
    public boolean EndOpModeButton() { return opMode.gamepad2.left_bumper && opMode.gamepad2.right_bumper; }
}

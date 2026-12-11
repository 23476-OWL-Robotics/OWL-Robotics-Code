package org.firstinspires.ftc.teamcode.Util.Mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Util.Utilities;

public class Lights {

    public enum LightColors {
        BLUE,
        GREEN,
        RED,
        PURPLE,
        YELLOW,
        WHITE,
        OFF
    }

    Servo leftLED;
    Servo rightLED;

    public Lights(OpMode o) {
        leftLED = o.hardwareMap.get(Servo.class, "leftLED");
        rightLED = o.hardwareMap.get(Servo.class, "rightLED");

        Utilities.Set_PWM_Range(leftLED, new PwmControl.PwmRange(500, 2500));
        Utilities.Set_PWM_Range(rightLED, new PwmControl.PwmRange(500, 2500));
    }

    public void SetColor(LightColors c) {

        switch (c) {
            case BLUE: {
                leftLED.setPosition(0.611);
                leftLED.setPosition(0.611);
            } break;
            case GREEN: {
                leftLED.setPosition(0.500);
                rightLED.setPosition(0.500);
            } break;
            case RED: {
                leftLED.setPosition(0.277);
                rightLED.setPosition(0.277);
            } break;
            case PURPLE: {
                leftLED.setPosition(0.7);
                rightLED.setPosition(0.7);
            } break;
            case YELLOW: {
                leftLED.setPosition(0.388);
                rightLED.setPosition(0.388);
            } break;
            case WHITE: {
                leftLED.setPosition(1);
                rightLED.setPosition(1);
            } break;
            case OFF: {
                leftLED.setPosition(0);
                rightLED.setPosition(0);
            } break;
        }
    }
}

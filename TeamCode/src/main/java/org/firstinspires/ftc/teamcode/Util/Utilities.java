package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;

import org.opencv.core.Point;

import java.util.Arrays;
import java.util.List;

public class Utilities {

    public enum TeamColor {
        RED,
        BLUE
    }

    public enum LaunchZone {
        NORTH,
        SOUTH
    }

    public enum RobotStates {
        INTAKE,
        LAUNCH_HOLD,
        LAUNCH,
        CLEAR,
        HOLD,
        END
    }

    // Global Variables (These will change between matches)
    public static TeamColor TeamColor;
    public static LaunchZone Zone;

    // Final Variables (These do not change)
    public static final List<Point> RedSouthLaunchArea = Arrays.asList(
            new Point(0, 0),
            new Point(60, 60),
            new Point(120, 0)
    );
    public static final List<Point> RedNorthLaunchArea = Arrays.asList(
            new Point(0, 144),
            new Point(60, 84),
            new Point(120, 144)
    );
    public static final List<Point> BlueSouthLaunchArea = Arrays.asList(
            new Point(24, 0),
            new Point(84, 60),
            new Point(144, 0)
    );
    public static final List<Point> BlueNorthLaunchArea = Arrays.asList(
            new Point(24, 144),
            new Point(84, 84),
            new Point(144, 144)
    );

    public static final Point RedNorthBucketLocation = new Point(60, 84);
    public static final Point RedSouthBucketLocation = new Point(60, 60);
    public static final Point BlueNorthBucketLocation = new Point(84, 84);
    public static final Point BlueSouthBucketLocation = new Point(84, 60);

    public static final double BucketHeight = 48.0;

    public static Point GetCurrentBucketLocation() {
        Point value = new Point(0, 0);

        switch (TeamColor) {
            case RED: {
                if (Zone == LaunchZone.NORTH) value = RedNorthBucketLocation;
                else value = RedSouthBucketLocation;
            } break;
            case BLUE: {
                if (Zone == LaunchZone.NORTH) value = BlueNorthBucketLocation;
                else value = BlueSouthBucketLocation;
            } break;
        }

        return value;
    }

    // Universal Functions

    // Sets the PWM Range of a servo
    public static void Set_PWM_Range(Servo servo, PwmControl.PwmRange range) {
        ServoControllerEx controllerEx = (ServoControllerEx) servo.getController();
        controllerEx.setServoPwmRange(servo.getPortNumber(), range);
    }
    public static void Set_PWM_Range(CRServo servo, PwmControl.PwmRange range) {
        ServoControllerEx controllerEx = (ServoControllerEx) servo.getController();
        controllerEx.setServoPwmRange(servo.getPortNumber(), range);
    }

    // Function to check if a point is within a defined polygon
    public static boolean Point_Within_Polygon(Pose point, List<Point> polygon) {

        boolean inside = false;
        int n = polygon.size();

        // j tracks the previous vertex, i tracks the current vertex
        for(int i = 0, j = n-1; i < n; j = i++) {
            double xi = polygon.get(i).x, yi = polygon.get(i).y;
            double xj = polygon.get(j).x, yj = polygon.get(j).y;

            // Check if the Points Y-Coordinate is between the edge's Y-Endpoints
            boolean intersectY = ((yi > point.y()) != (yj > point.y()));

            // Calculate the X-Coordinate of the intersection and check if the point is to its left
            if (intersectY && (point.x() < (xj - xi) * (point.y() - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
        }

        return inside;
    }
}

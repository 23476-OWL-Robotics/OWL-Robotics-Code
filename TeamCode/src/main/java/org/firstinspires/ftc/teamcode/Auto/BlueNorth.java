package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.Blue;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Lights;

@Autonomous(name = "BlueNorth", group = "Blue", preselectTeleOp = "Blue")
public class BlueNorth extends OpMode {

    Follower follower;
    Lights lights;

    int state = 0;

    final Pose startPose = new Pose(135, 128.5, Math.toDegrees(180));
    final Pose controlPoint = new Pose(110, 95);
    final Pose parkPose = new Pose(130, 50, 180);

    final Path park = Paths.curve(startPose, controlPoint, parkPose).linear(startPose.heading(), parkPose.heading());

    @Override
    public void init() {
        lights = new Lights(this);
        lights.SetColor(Lights.LightColors.PURPLE);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Blue.StartPose = follower.pose();
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case 0:
                follower.follow(park);
                state = 1;
                break;
            case 1:
                if (follower.atParametricEnd()) state = 2;
                break;
            case 2:
                Blue.StartPose = follower.pose();
                terminateOpModeNow();
                break;
        }
    }
}

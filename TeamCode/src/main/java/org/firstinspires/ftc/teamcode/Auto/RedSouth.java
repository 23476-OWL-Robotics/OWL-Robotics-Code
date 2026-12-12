package org.firstinspires.ftc.teamcode.Auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.Red;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Lights;

@Autonomous(name = "RedNorth", group = "Red", preselectTeleOp = "Red")
public class RedSouth extends OpMode {

    Follower follower;
    Lights lights;

    int state = 0;

    final Pose startPose = new Pose(9, 16.5, Math.toDegrees(0));
    final Pose controlPoint = new Pose(34, 49);
    final Pose parkPose = new Pose(14, 94, 180);

    final Path park = Paths.curve(startPose, controlPoint, parkPose).linear(startPose.heading(), parkPose.heading());

    @Override
    public void init() {
        lights = new Lights(this);
        lights.SetColor(Lights.LightColors.PURPLE);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Red.StartPose = follower.pose();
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
                Red.StartPose = follower.pose();
                terminateOpModeNow();
                break;
        }
    }
}

package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.Util.GamepadMappings;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Lights;
import org.firstinspires.ftc.teamcode.Util.Mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.Util.Utilities;

@TeleOp
public class Blue extends OpMode {

    public static Pose StartPose = new Pose(135, 128.5, Math.toDegrees(180));

    Drivetrain drivetrain;
    Intake intake;
    Transfer transfer;
    Launcher launcher;
    Lights lights;

    GamepadMappings mappings;

    Follower follower;
    Timer swapTimer;
    Timer launchTimer;

    Utilities.RobotStates robotState;
    Utilities.RobotStates oldState;

    boolean updateNeeded;
    boolean opModeStarted;

    @Override
    public void init() {
        mappings = new GamepadMappings(this);
        drivetrain = new Drivetrain(this, mappings);

        intake = new Intake(this);
        transfer = new Transfer(this);
        launcher = new Launcher(this);
        lights = new Lights(this);

        drivetrain.Init(Math.toDegrees(StartPose.heading()));
        intake.Init();
        transfer.Init();
        launcher.Init(StartPose);

        lights.SetColor(Lights.LightColors.PURPLE);

        follower = Constants.create(hardwareMap);
        follower.setPose(StartPose);

        swapTimer = new Timer();
        launchTimer = new Timer();

        Utilities.TeamColor = Utilities.TeamColor.BLUE;
        robotState = Utilities.RobotStates.HOLD;
        OpModeUpdate();
    }

    @Override
    public void loop() {
        follower.update();

        if (!opModeStarted) {
            if (mappings.StartOpModeButton()) {
                opModeStarted = true;
                robotState = Utilities.RobotStates.INTAKE;
                oldState = Utilities.RobotStates.INTAKE;
                updateNeeded = true;
            }
            return;
        }

        drivetrain.FieldCentric();

        if (mappings.ClearRobotButton()) {
            robotState = Utilities.RobotStates.CLEAR;
            updateNeeded = true;
            return;
        }

        if (robotState == Utilities.RobotStates.LAUNCH_HOLD) {
            if (launcher.IsReady()) lights.SetColor(Lights.LightColors.GREEN);
            else lights.SetColor(Lights.LightColors.YELLOW);
        }

        if (mappings.StateSwapButton() && robotState == Utilities.RobotStates.INTAKE && swapTimer.milliseconds() > 1000) {
            robotState = Utilities.RobotStates.LAUNCH_HOLD;
            updateNeeded = true;
            swapTimer.reset();
        } else if (mappings.StateSwapButton() && swapTimer.milliseconds() > 1000) {
            robotState = Utilities.RobotStates.INTAKE;
            updateNeeded = true;
            swapTimer.reset();
        }

        if (mappings.RobotLaunchButton() && robotState == Utilities.RobotStates.LAUNCH_HOLD && launcher.IsReady()) {
            robotState = Utilities.RobotStates.LAUNCH;
            updateNeeded = true;
            launchTimer.reset();
        }
        if (robotState == Utilities.RobotStates.LAUNCH && launchTimer.milliseconds() > 4000) {
            robotState = Utilities.RobotStates.INTAKE;
            updateNeeded = true;
        }

        if (mappings.EndOpModeButton()) {
            robotState = Utilities.RobotStates.END;
            updateNeeded = true;
        }

        OpModeUpdate();
        oldState = robotState;
    }

    private void OpModeUpdate() {
        telemetry.addData("Robot State", robotState);
        telemetry.addData("Robot Pos X", follower.pose().x());
        telemetry.addData("Robot Pos Y", follower.pose().y());
        telemetry.addData("Robot Heading", Math.toDegrees(follower.pose().heading()));
        drivetrain.Telemetry(telemetry);
        transfer.Telemetry(telemetry);
        launcher.Telemetry(telemetry);
        telemetry.update();

        if (updateNeeded)  {
            switch (robotState) {
                case INTAKE:
                    Intake();
                    break;
                case LAUNCH_HOLD:
                    LaunchHold();
                    break;
                case LAUNCH:
                    Launch();
                    break;
                case CLEAR:
                    Clear();
                    break;
                case HOLD:
                    Hold();
                    break;
                case END:
                    terminateOpModeNow();
                    break;
            }

            updateNeeded = false;
        }

        launcher.Update(follower.pose());
    }

    private void Intake() {
        lights.SetColor(Lights.LightColors.BLUE);
        intake.SetIntakeState(Intake.IntakeState.FORWARD);
        transfer.SetTransferState(Transfer.TransferState.INTAKE);
        launcher.SetLauncherState(Launcher.LauncherState.IDLE);
    }
    private void LaunchHold() {
        lights.SetColor(Lights.LightColors.YELLOW);
        intake.SetIntakeState(Intake.IntakeState.STOP);
        transfer.SetTransferState(Transfer.TransferState.STOP);
        launcher.SetLauncherState(Launcher.LauncherState.ACTIVE);
    }
    private void Launch() {
        lights.SetColor(Lights.LightColors.GREEN);
        intake.SetIntakeState(Intake.IntakeState.FORWARD);
        transfer.SetTransferState(Transfer.TransferState.LAUNCH);
        launcher.SetLauncherState(Launcher.LauncherState.ACTIVE);
    }
    private void Clear() {
        lights.SetColor(Lights.LightColors.RED);
        intake.SetIntakeState(Intake.IntakeState.REVERSE);
        transfer.SetTransferState(Transfer.TransferState.REVERSE);
        launcher.SetLauncherState(Launcher.LauncherState.IDLE);
    }
    private void Hold() {
        lights.SetColor(Lights.LightColors.PURPLE);
        intake.SetIntakeState(Intake.IntakeState.STOP);
        transfer.SetTransferState(Transfer.TransferState.STOP);
        launcher.SetLauncherState(Launcher.LauncherState.STOP);
    }
}

package org.firstinspires.ftc.teamcode.game;

import static org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand.FLOWER_SERVO_UP;
import static org.firstinspires.ftc.teamcode.commands.ShootCommand.GATE_CLOSE_POSITION;
import static org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.CONTROL_HUB_LOGO_FACING_DIRECTION;
import static org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.CONTROL_HUB_USB_FACING_DIRECTION;
import static org.firstinspires.ftc.teamcode.util.PoseStorage.autonomousEndPose;
import static org.firstinspires.ftc.teamcode.util.paths.AutonomousPaths.robotHeight;
import static org.firstinspires.ftc.teamcode.util.paths.AutonomousPaths.robotWidth;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.ReverseCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.commands.ScoringCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ScoringSubsystem;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

import java.util.List;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="TeleOp Main")
public class TeleOp extends OpMode {
    MecanumDriveSubsystem mecanumDriveSubsystem;
    IntakeSubsystem intakeSubsystem;
    ScoringSubsystem scoringSubsystem;
    FlowerSubsystem flowerSubsystem;
    DriveCommand driveCommand;
    IntakeCommand intakeCommand;
    ScoringCommand scoringCommand;
    FlowerIntakeCommand flowerIntakeCommand;
    ReverseCommand reverseCommand;
    ShootCommand shootCommand;
    IMU imu;
    GamepadEx gamepadEx;
    Follower follower;
    TelemetryManager telemetryManager;
    GateSubsystem gateSubsystem;
    List<LynxModule> allHubs;
    @Override
    public void init () {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Objects
        imu = hardwareMap.get(IMU.class,"imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(CONTROL_HUB_LOGO_FACING_DIRECTION, CONTROL_HUB_USB_FACING_DIRECTION)));

        telemetryManager = PanelsTelemetry.INSTANCE.getTelemetry();

        gamepadEx = new GamepadEx(gamepad1);
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(autonomousEndPose);

        // Subsystems
        mecanumDriveSubsystem = new MecanumDriveSubsystem(hardwareMap,imu,telemetryManager);
        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetryManager);
        scoringSubsystem = new ScoringSubsystem(hardwareMap, telemetryManager);
        flowerSubsystem = new FlowerSubsystem(hardwareMap, telemetryManager);
        gateSubsystem = new GateSubsystem(hardwareMap, telemetryManager);

        // Commands
        driveCommand = new DriveCommand(gamepadEx, mecanumDriveSubsystem);
        intakeCommand = new IntakeCommand(intakeSubsystem);
        flowerIntakeCommand = new FlowerIntakeCommand(flowerSubsystem, intakeSubsystem);
        reverseCommand = new ReverseCommand(intakeSubsystem);
        scoringCommand = new ScoringCommand(scoringSubsystem, follower);
        shootCommand = new ShootCommand(gateSubsystem);

        // Bindings
        mecanumDriveSubsystem.setDefaultCommand(driveCommand);
        scoringSubsystem.setDefaultCommand(scoringCommand);
        intakeSubsystem.setDefaultCommand(intakeCommand);
        gamepadEx.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(() -> mecanumDriveSubsystem.resetIMU());
        gamepadEx.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(shootCommand);
        gamepadEx.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenHeld(flowerIntakeCommand);
        gamepadEx.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenHeld(reverseCommand);
        gamepadEx.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> PoseStorage.TEAM = "B");
        gamepadEx.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> PoseStorage.TEAM = "R");
        gamepadEx.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(() -> {
                    follower.setPose(new Pose(robotWidth / 2, robotHeight / 2, Math.toRadians(90)));
                    scoringSubsystem.setPosition(follower.pose());
                });
    }

    @Override
    public void start() {
        // 192.168.43.1
        flowerSubsystem.setServoPosition(FLOWER_SERVO_UP);
        gateSubsystem.setGatePosition(GATE_CLOSE_POSITION);
    }

    @Override
    public void loop () {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        CommandScheduler.getInstance().run();
        follower.update();
        telemetryManager.update();
        autonomousEndPose = follower.pose();
        gamepadEx.readButtons();
    }

    @Override
    public void stop () {
        autonomousEndPose = follower.pose();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().reset();
    }
}

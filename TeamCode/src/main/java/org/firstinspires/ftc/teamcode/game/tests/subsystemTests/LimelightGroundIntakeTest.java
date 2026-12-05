package org.firstinspires.ftc.teamcode.game.tests.subsystemTests;

import static org.firstinspires.ftc.teamcode.commands.FlowerIntakeCommand.FLOWER_SERVO_UP;
import static org.firstinspires.ftc.teamcode.commands.IntakeCommand.INTAKE_MOTOR_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.CONTROL_HUB_LOGO_FACING_DIRECTION;
import static org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem.CONTROL_HUB_USB_FACING_DIRECTION;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.util.PIDController;

import java.util.List;

@Configurable
@TeleOp(name = "Limelight Ground Intake Test", group = "Test")
public class LimelightGroundIntakeTest extends OpMode {

    public static double TURN_KP = 0.02;
    public static double TURN_KI = 0.0;
    public static double TURN_KD = 0.0;
    public static double TURN_KF = 0.0;
    public static boolean REVERSE_TURN = true;
    public static double FORWARD_POWER = 0.35;
    public static double MIN_POLLEN_TA = 0.2;
    public static int TARGET_POLLEN_COUNT = 3;

    private MecanumDriveSubsystem driveSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private FlowerSubsystem flowerSubsystem;
    private IntakeCommand intakeCommand;
    private TelemetryManager telemetryManager;
    private List<LynxModule> allHubs;

    private PIDController turnController;
    private ElapsedTime turnTimer;

    private boolean isChasing = false;
    private boolean prevA = false;
    private boolean prevX = false;

    @Override
    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            hub.clearBulkCache();
        }

        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                CONTROL_HUB_LOGO_FACING_DIRECTION,
                CONTROL_HUB_USB_FACING_DIRECTION
        )));

        telemetryManager = PanelsTelemetry.INSTANCE.getTelemetry();
        driveSubsystem = new MecanumDriveSubsystem(hardwareMap, imu, telemetryManager);
        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetryManager);
        flowerSubsystem = new FlowerSubsystem(hardwareMap, telemetryManager);
        intakeCommand = new IntakeCommand(intakeSubsystem);

        turnController = new PIDController(TURN_KP, TURN_KI, TURN_KD, TURN_KF);
        turnController.setTarget(0);
        turnTimer = new ElapsedTime();

        intakeCommand.schedule();
    }

    @Override
    public void start() {
        flowerSubsystem.setServoPosition(FLOWER_SERVO_UP);
        isChasing = false;
    }

    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        CommandScheduler.getInstance().run();
        handleGamepad();

        if (isChasing) {
            updateChase();
        } else {
            driveSubsystem.robotCentricDrive(0, 0, 0);
        }

        updateTelemetry();
    }

    @Override
    public void stop() {
        driveSubsystem.robotCentricDrive(0, 0, 0);
        intakeSubsystem.setMotorPower(0);
        intakeSubsystem.stopLimelight();
        CommandScheduler.getInstance().reset();
    }

    private void handleGamepad() {
        boolean currA = gamepad1.a;
        boolean currX = gamepad1.x;

        if (true) {
            isChasing = true;
            turnController.reset();
            turnTimer.reset();
            flowerSubsystem.setServoPosition(FLOWER_SERVO_UP);
            intakeSubsystem.setMotorPower(INTAKE_MOTOR_POWER);
        }

        if (currX && !prevX) {
            stopTest();
        }

        prevA = currA;
        prevX = currX;
    }

    private void updateChase() {
        if (intakeSubsystem.getPollenCount() >= TARGET_POLLEN_COUNT) {
            stopTest();
            return;
        }

        turnController.setConstants(TURN_KP, TURN_KI, TURN_KD, TURN_KF);

        LLResult result = intakeSubsystem.getLatestLimelightResult();
        if (result != null && result.isValid() && intakeSubsystem.hasValidPollenTarget(MIN_POLLEN_TA)) {
            double turn = Range.clip(
                    turnController.calculateOutput(result.getTx(), turnTimer.seconds()),
                    -1.0,
                    1.0
            );
            if (REVERSE_TURN) turn *= -1;
            turnTimer.reset();
            driveSubsystem.robotCentricDrive(0, FORWARD_POWER, turn);
        } else {
            turnController.reset();
            turnTimer.reset();
            driveSubsystem.robotCentricDrive(0, 0, 0);
        }
    }

    private void stopTest() {
        isChasing = false;
        driveSubsystem.robotCentricDrive(0, 0, 0);
        intakeSubsystem.setMotorPower(0);
    }

    private void updateTelemetry() {
        LLResult ll = intakeSubsystem.getLatestLimelightResult();
        boolean hasTarget = ll != null && ll.isValid()
                && intakeSubsystem.hasValidPollenTarget(MIN_POLLEN_TA);

        telemetry.addData("Controls", "A: Start Chase | X: Stop");
        telemetry.addData("Mode", isChasing ? (hasTarget ? "CHASING" : "WAITING (NO TARGET)") : "IDLE");
        telemetry.addData("Pollen Count", intakeSubsystem.getPollenCount());

        if (ll != null && ll.isValid()) {
            telemetry.addData("LL tx", String.format("%.2f", ll.getTx()));
            telemetry.addData("LL ty", String.format("%.2f", ll.getTy()));
            telemetry.addData("LL ta", String.format("%.2f", ll.getTa()));
        } else {
            telemetry.addData("LL Target", "NONE");
        }

        telemetry.update();
    }
}
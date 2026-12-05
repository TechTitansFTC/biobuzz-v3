package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.util.PIDController;

import kotlin.reflect.KDeclarationContainer;

@Configurable
public class IntakeCommand extends CommandBase {
    public static double INTAKE_MOTOR_KP = 0;
    public static double INTAKE_MOTOR_KI = 0;
    public static double INTAKE_MOTOR_KD = 0;
    public static double INTAKE_MOTOR_KF = 0;
    public static double INTAKE_MOTOR_KV = 0.000167;
    public static double INTAKE_TARGET_RPM = 500;
    public static double INTAKE_MOTOR_POWER = 1;
    public static double LEFT_INTAKE_PIVOT_SERVO_DOWN_POSITION = 0.6;
    public static double RIGHT_INTAKE_PIVOT_SERVO_DOWN_POSITION = 0.59;
    public static double LEFT_INTAKE_PIVOT_SERVO_UP_POSITION = 0.8;
    public static double LEFT_INTAKE_PIVOT_SERVO_MIDDLE_POSITION = 0.7;
    public static double RIGHT_INTAKE_PIVOT_SERVO_UP_POSITION = 0.45;
    public static double RIGHT_INTAKE_PIVOT_SERVO_MIDDLE_POSITION = 0.55;
    public static double INTAKE_PIVOT_UP_BUFFER_TIME = 0.25;
    public static boolean USE_SENSOR4_ONLY = false;
    private final IntakeSubsystem intakeSubsystem;
    private final PIDController pidController;
    private final ElapsedTime timer;
    private final ElapsedTime intakePIDTimer;
    public IntakeCommand(IntakeSubsystem intakeSubsystem) {
        this.intakeSubsystem = intakeSubsystem;
        this.pidController = new PIDController(INTAKE_MOTOR_KP, INTAKE_MOTOR_KI, INTAKE_MOTOR_KD, INTAKE_MOTOR_KF, INTAKE_MOTOR_KV);

        timer = new ElapsedTime();
        intakePIDTimer = new ElapsedTime();

        addRequirements(intakeSubsystem);
    }

    @Override
    public void execute() {
        pidController.setConstants(
                INTAKE_MOTOR_KP,
                INTAKE_MOTOR_KI,
                INTAKE_MOTOR_KD,
                INTAKE_MOTOR_KF,
                INTAKE_MOTOR_KV
        );
        double currentRPM = intakeSubsystem.getIntakeRPM();
        double outputPower = pidController.calculateOutput(currentRPM, intakePIDTimer.seconds());
        pidController.setTarget(INTAKE_TARGET_RPM);
        intakeSubsystem.setMotorPower(INTAKE_MOTOR_POWER);
        intakeSubsystem.setTargetIntakeRPM(INTAKE_TARGET_RPM);

        int count = 0;
        if (intakeSubsystem.getSensor1()) count++;
        if (intakeSubsystem.getSensor2()) count++;
        if (intakeSubsystem.getSensor3()) count++;
        if (intakeSubsystem.getSensor4()) count++;

        if ((USE_SENSOR4_ONLY && intakeSubsystem.getSensor1()) || count >= 4) {
            intakeSubsystem.setLeftIntakePivotServoPosition(LEFT_INTAKE_PIVOT_SERVO_UP_POSITION);
            intakeSubsystem.setRightIntakePivotServoPosition(RIGHT_INTAKE_PIVOT_SERVO_UP_POSITION);
            timer.reset();
        } else if (timer.seconds() < INTAKE_PIVOT_UP_BUFFER_TIME) {
            intakeSubsystem.setLeftIntakePivotServoPosition(LEFT_INTAKE_PIVOT_SERVO_UP_POSITION);
            intakeSubsystem.setRightIntakePivotServoPosition(RIGHT_INTAKE_PIVOT_SERVO_UP_POSITION);
        } else {
            intakeSubsystem.setLeftIntakePivotServoPosition(LEFT_INTAKE_PIVOT_SERVO_DOWN_POSITION);
            intakeSubsystem.setRightIntakePivotServoPosition(RIGHT_INTAKE_PIVOT_SERVO_DOWN_POSITION);
        }

        intakePIDTimer.reset();
    }

    @Override
    public void end(boolean interrupted) {
        intakeSubsystem.setMotorPower(0);
    }
}

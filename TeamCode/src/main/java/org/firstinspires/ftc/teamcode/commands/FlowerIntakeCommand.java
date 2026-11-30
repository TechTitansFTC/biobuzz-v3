package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.commands.IntakeCommand.INTAKE_MOTOR_POWER;
import static org.firstinspires.ftc.teamcode.commands.IntakeCommand.LEFT_INTAKE_PIVOT_SERVO_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.commands.IntakeCommand.LEFT_INTAKE_PIVOT_SERVO_MIDDLE_POSITION;
import static org.firstinspires.ftc.teamcode.commands.IntakeCommand.RIGHT_INTAKE_PIVOT_SERVO_DOWN_POSITION;
import static org.firstinspires.ftc.teamcode.commands.IntakeCommand.RIGHT_INTAKE_PIVOT_SERVO_MIDDLE_POSITION;

import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

@Configurable
public class FlowerIntakeCommand extends CommandBase { // TODO: increase intake pivot value when flower intake is down
    private final FlowerSubsystem flowerSubsystem;
    private final IntakeSubsystem intakeSubsystem;
    public static double FLOWER_SERVO_DOWN = 0.5;
    public static double FLOWER_SERVO_UP = 0.2;
    public FlowerIntakeCommand(FlowerSubsystem flowerSubsystem, IntakeSubsystem intakeSubsystem) {
        this.flowerSubsystem = flowerSubsystem;
        this.intakeSubsystem = intakeSubsystem;

        addRequirements(flowerSubsystem, intakeSubsystem);
    }

    @Override
    public void initialize() {
        flowerSubsystem.setServoPosition(FLOWER_SERVO_DOWN);
        intakeSubsystem.setMotorPower(INTAKE_MOTOR_POWER);
        intakeSubsystem.setRightIntakePivotServoPosition(RIGHT_INTAKE_PIVOT_SERVO_MIDDLE_POSITION);
        intakeSubsystem.setLeftIntakePivotServoPosition(LEFT_INTAKE_PIVOT_SERVO_MIDDLE_POSITION);
    }

    @Override
    public void end(boolean interrupted) {
        flowerSubsystem.setServoPosition(FLOWER_SERVO_UP);
        intakeSubsystem.setRightIntakePivotServoPosition(RIGHT_INTAKE_PIVOT_SERVO_DOWN_POSITION);
        intakeSubsystem.setLeftIntakePivotServoPosition(LEFT_INTAKE_PIVOT_SERVO_DOWN_POSITION);
    }
}

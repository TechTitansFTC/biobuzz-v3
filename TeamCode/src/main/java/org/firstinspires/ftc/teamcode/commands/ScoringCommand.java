package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.util.PoseStorage.TEAM;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.ScoringSubsystem;
import org.firstinspires.ftc.teamcode.util.InterpolatingTable;
import org.firstinspires.ftc.teamcode.util.PIDController;

@Configurable
public class ScoringCommand extends CommandBase {
    public static double RETAIN_BEARING_TIME = 0.1; // seconds
    public static double TURRET_PUSH_BACK_POWER = 0.4; // power out of 1
    public static double POLLEN_TURRET_SERVO_CONTROLLER_KP = 0.003;
    public static double POLLEN_TURRET_SERVO_CONTROLLER_KI = 0.003;
    public static double POLLEN_TURRET_SERVO_CONTROLLER_KD = 0.0001;
    public static double POLLEN_TURRET_SERVO_CONTROLLER_KF = 0.03;
    public static double POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KP = 0.003;
    public static double POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KI = 0.001;
    public static double POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KD = 0;
    public static double POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KF = 0.03;
    public static double POLLEN_SHOOTER_MOTOR_CONTROLLER_KP = 0.0002;
    public static double POLLEN_SHOOTER_MOTOR_CONTROLLER_KI = 0;
    public static double POLLEN_SHOOTER_MOTOR_CONTROLLER_KD = 0;
    public static double POLLEN_SHOOTER_MOTOR_CONTROLLER_KF = 0.032624286;
    public static double POLLEN_SHOOTER_MOTOR_CONTROLLER_KV = 0.000167;
    public static double TURRET_HYSTERESIS_BUFFER = 10.0; // Allows up to ±190° before unwinding
    public static double TURRET_HARD_STOP_DEGREES = 195.0; // Stops outward power before the ±209.45° encoder rollover
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double TARGET_X_RED = 55.5;
    public static double TARGET_X_BLUE = 84;
    public static double TARGET_Y_DOWN = 55;
    public static double TARGET_Y_UP = 85.5;
    public static double FIELD_MID_Y = 72;
    public static double TARGET_TURRET_ROTATION_DEGREES = 361;
    public static double TARGET_SHOOTER_MOTOR_RPM = -1;
    public static boolean RETAIN_BEARING_TO_ZERO = true;

    private final ScoringSubsystem scoringSubsystem;
    private final Follower follower;
    private final PIDController pollenTurretServoController;
    private final PIDController pollenTurretMotorController;
    private final ElapsedTime controllerTimer;
    private final ElapsedTime bearingRetainerTimer;

    private double pollenTurretServoPower;
    private double pollenTurretMotorPower;
    private double bearing;

    private final InterpolatingTable rpmTable;
    private final InterpolatingTable hoodTable;

    public ScoringCommand(ScoringSubsystem scoringSubsystem, Follower follower) {
        this.scoringSubsystem = scoringSubsystem;
        this.follower = follower;

        controllerTimer = new ElapsedTime();
        bearingRetainerTimer = new ElapsedTime();

        pollenTurretServoPower = 0;
        pollenTurretMotorPower = 0;

        bearing = 0;

        rpmTable = new InterpolatingTable();
        hoodTable = new InterpolatingTable();

        rpmTable.put(6, 4000);
        rpmTable.put(69.31, 4000);
        rpmTable.put(48, 3650);
        rpmTable.put(46.68, 3575 );
        rpmTable.put(41.14, 3500);
        rpmTable.put(37.00, 3475);
        rpmTable.put(33, 3300);
        rpmTable.put(27.65, 3250);
        rpmTable.put(0, 3350);

        hoodTable.put(0, 0);

        pollenTurretServoController = new PIDController(POLLEN_TURRET_SERVO_CONTROLLER_KP, POLLEN_TURRET_SERVO_CONTROLLER_KI,
                POLLEN_TURRET_SERVO_CONTROLLER_KD, POLLEN_TURRET_SERVO_CONTROLLER_KF);
        pollenTurretMotorController = new PIDController(POLLEN_SHOOTER_MOTOR_CONTROLLER_KP, POLLEN_SHOOTER_MOTOR_CONTROLLER_KI,
                POLLEN_SHOOTER_MOTOR_CONTROLLER_KD, POLLEN_SHOOTER_MOTOR_CONTROLLER_KF, POLLEN_SHOOTER_MOTOR_CONTROLLER_KV);

        addRequirements(scoringSubsystem);
    }

    @Override
    public void initialize() {
        controllerTimer.reset();
        bearingRetainerTimer.reset();
    }

    @Override
    public void execute() {
        pollenTurretServoController.setConstants(POLLEN_TURRET_SERVO_CONTROLLER_KP, POLLEN_TURRET_SERVO_CONTROLLER_KI,
                POLLEN_TURRET_SERVO_CONTROLLER_KD, POLLEN_TURRET_SERVO_CONTROLLER_KF);
        pollenTurretMotorController.setConstants(POLLEN_SHOOTER_MOTOR_CONTROLLER_KP, POLLEN_SHOOTER_MOTOR_CONTROLLER_KI,
                POLLEN_SHOOTER_MOTOR_CONTROLLER_KD, POLLEN_SHOOTER_MOTOR_CONTROLLER_KF, POLLEN_SHOOTER_MOTOR_CONTROLLER_KV);

        scoringSubsystem.setPosition(follower.pose());
        double currX = scoringSubsystem.getCurrX();
        double currY = scoringSubsystem.getCurrY();
        double currHeading = scoringSubsystem.getCurrHeading();

        double targetX;
        double targetY;
        if (TEAM.equals("R")) {
            targetX = TARGET_X_RED;
        } else {
            targetX = TARGET_X_BLUE;
        }
        if (currY >= FIELD_MID_Y) {
            targetY = TARGET_Y_UP;
        } else {
            targetY = TARGET_Y_DOWN;
        }

        double xDiff = targetX - currX;
        double yDiff = targetY - currY;

        // Motor Power
        scoringSubsystem.setDistanceToTarget(xDiff, yDiff);

        double distanceToTarget = scoringSubsystem.getDistanceToTarget();
        double pollenTurretTargetRPM = POLLEN_TURRET_VELOCITY_MODEL(distanceToTarget);
        if (TARGET_SHOOTER_MOTOR_RPM != -1) pollenTurretTargetRPM = TARGET_SHOOTER_MOTOR_RPM;
        double pollenTurretCurrentRPM = scoringSubsystem.getPollenShooterRPM();
        pollenTurretMotorController.setTarget(pollenTurretTargetRPM);
        double rawPower = pollenTurretMotorController.calculateOutput(pollenTurretCurrentRPM, controllerTimer.seconds());
        double voltage = scoringSubsystem.getBatteryVoltage();
        pollenTurretMotorPower = rawPower * (NOMINAL_VOLTAGE / voltage);

        double hoodTargetPos = HOOD_TURRET_POSITION_MODEL(distanceToTarget);

        scoringSubsystem.setHoodPosition(hoodTargetPos);

        // Servo Power
        double offsetDegreesPollen = scoringSubsystem.getBearing();
        scoringSubsystem.setAngleToTarget(xDiff, yDiff);
        double currentValuePollenTurretServo = scoringSubsystem.getPollenTurretAngleDegrees();

        double targetAngle;
        if (offsetDegreesPollen != 361 || bearingRetainerTimer.seconds() <= RETAIN_BEARING_TIME) {
            pollenTurretServoController.setConstants(
                    POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KP,
                    POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KI,
                    POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KD,
                    POLLEN_TURRET_SERVO_CAMERA_CONTROLLER_KF
            );
            if (offsetDegreesPollen != 361) {
                bearing = offsetDegreesPollen;
                bearingRetainerTimer.reset();
            } else if (RETAIN_BEARING_TO_ZERO) {
                bearing = 0;
            }

            targetAngle = wrapAngle(currentValuePollenTurretServo - bearing);
        } else {
            pollenTurretServoController.setConstants(
                    POLLEN_TURRET_SERVO_CONTROLLER_KP,
                    POLLEN_TURRET_SERVO_CONTROLLER_KI,
                    POLLEN_TURRET_SERVO_CONTROLLER_KD,
                    POLLEN_TURRET_SERVO_CONTROLLER_KF
            );
            double fieldAngleToTarget = scoringSubsystem.getAngleToTarget();
            targetAngle = wrapAngle(fieldAngleToTarget - currHeading);
            if (TARGET_TURRET_ROTATION_DEGREES != 361) {
                targetAngle = TARGET_TURRET_ROTATION_DEGREES;
            }
        }

// Apply hysteresis so the turret doesn't jitter back and forth across ±180°
        targetAngle = applyTurretHysteresis(targetAngle, currentValuePollenTurretServo);

        pollenTurretServoController.setTarget(targetAngle);
        pollenTurretServoPower = pollenTurretServoController.calculateOutput(
                currentValuePollenTurretServo,
                controllerTimer.seconds()
        );

// Software hard-stop: block power that pushes further toward the encoder rollover
// (Swap > 0 and < 0 if positive servo power decreases getPollenTurretAngleDegrees())
        if (currentValuePollenTurretServo >= TURRET_HARD_STOP_DEGREES) {
            pollenTurretServoPower = Math.min(pollenTurretServoPower, -TURRET_PUSH_BACK_POWER);
        } else if (currentValuePollenTurretServo <= -TURRET_HARD_STOP_DEGREES) {
            pollenTurretServoPower = Math.max(pollenTurretServoPower, TURRET_PUSH_BACK_POWER);
        }

        scoringSubsystem.setPollenShooterTargetRPM(pollenTurretMotorController.getTarget());
        scoringSubsystem.setTargetPollenTurretAngleDegrees(pollenTurretServoController.getTarget());
        scoringSubsystem.setPollenTurretServoPower(pollenTurretServoPower);
        scoringSubsystem.setPollenTurretShooterPower(pollenTurretMotorPower);
        controllerTimer.reset();

        scoringSubsystem.setPollenShooterTargetRPM(pollenTurretMotorController.getTarget());
        scoringSubsystem.setTargetPollenTurretAngleDegrees(pollenTurretServoController.getTarget());
        scoringSubsystem.setPollenTurretServoPower(pollenTurretServoPower);
        scoringSubsystem.setPollenTurretShooterPower(pollenTurretMotorPower);
        controllerTimer.reset();
    }

    @Override
    public void end(boolean interrupted) {
        scoringSubsystem.setPollenTurretServoPower(0);
        scoringSubsystem.setPollenTurretShooterPower(0);
        scoringSubsystem.stopCamera();
    }


    private double POLLEN_TURRET_VELOCITY_MODEL(double distanceToTarget) {
        return rpmTable.get(distanceToTarget);
    }

    private double HOOD_TURRET_POSITION_MODEL(double distanceToTarget) {
        return hoodTable.get(distanceToTarget);
    }

    private double wrapAngle(double degrees) {
        while (degrees > 180) {
            degrees -= 360;
        }
        while (degrees < -180) {
            degrees += 360;
        }
        return degrees;
    }

    private double applyTurretHysteresis(double wrappedTarget, double currentTurretAngle) {
        if (currentTurretAngle > 0 && wrappedTarget < -180.0 + TURRET_HYSTERESIS_BUFFER) {
            return wrappedTarget + 360.0;
        }
        if (currentTurretAngle < 0 && wrappedTarget > 180.0 - TURRET_HYSTERESIS_BUFFER) {
            return wrappedTarget - 360.0;
        }
        return wrappedTarget;
    }
}

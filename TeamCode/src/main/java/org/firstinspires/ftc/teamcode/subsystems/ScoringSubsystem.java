package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.util.PoseStorage.TEAM;

import android.util.Size;

import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.util.PanelsFrameSource;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Configurable
public class ScoringSubsystem extends SubsystemBase {
    public static boolean RIGHT_POLLEN_TURRET_MOTOR_REVERSED = false;
    public static boolean LEFT_POLLEN_TURRET_MOTOR_REVERSED = false;
    public static boolean POLLEN_TURRET_CAMERA_REVERSED = true;
    public static double POLLEN_SHOOTER_RPM_FILTER = 0.3;
    public static double ENCODER_TO_TURRET_RATIO = 1.1636;
    public static boolean REVERSE_TURRET_ENCODER_DIRECTION = true;
    public static boolean REVERSE_TURRET_MOTOR_ENCODER_DIRECTION = true;
    public static double CHECK_VOLTAGE_TIME = 0.5;

    private final DcMotorEx rightPollenTurretMotor;
    private final DcMotorEx leftPollenTurretMotor;
    private final CRServo pollenTurretServo;
    private final Servo hoodServo;
    private final AnalogInput pollenTurretEncoder;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal pollenTurretCamera;
    private final VoltageSensor battery;
    private double batteryVoltage;
    private final TelemetryManager telemetry;
    private final ElapsedTime voltageTimer;
    private double filteredRpm = 0;
    private boolean firstShooterUpdate = true;
    private double targetMotorRPM = 0;
    private double lastRawEncoderDeg = 0;
    private int encoderRotations = 0;
    private double continuousTurretAngle = 0;
    private boolean firstEncoderRead = true;
    private double currX;
    private double currY;
    private double currHeading;
    private double angleToTarget;
    private double distanceToTarget;
    private double targetTurretAngle;
    public ScoringSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry) {
        this.telemetry = telemetry;

        rightPollenTurretMotor = hardwareMap.get(DcMotorEx.class, "rightPollenShooter"); // expansion hub motor 2
        leftPollenTurretMotor = hardwareMap.get(DcMotorEx.class, "leftPollenShooter"); // expansion hub motor 3
        pollenTurretServo = hardwareMap.get(CRServo.class, "pollenTurret"); // control hub servo 5
        hoodServo = hardwareMap.get(Servo.class, "hood");

        pollenTurretEncoder = hardwareMap.get(AnalogInput.class, "pollenEncoder"); // control hub analog 0

        rightPollenTurretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftPollenTurretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightPollenTurretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftPollenTurretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        setPosition(PoseStorage.autonomousEndPose);

        angleToTarget = 0;
        distanceToTarget = 0;
        targetTurretAngle = 0;
        currX = 0;
        currY = 0;

        if (RIGHT_POLLEN_TURRET_MOTOR_REVERSED) {
            rightPollenTurretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        if (LEFT_POLLEN_TURRET_MOTOR_REVERSED) {
            leftPollenTurretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        }

        battery = hardwareMap.voltageSensor.iterator().next();
        aprilTag = new AprilTagProcessor.Builder().setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES).build();
        voltageTimer = new ElapsedTime();
        voltageTimer.reset();
        batteryVoltage = battery.getVoltage();

        PanelsFrameSource panelsFrames = new PanelsFrameSource();
        pollenTurretCamera = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "pollenTurretCamera"))
                .setCameraResolution(new Size(1280, 800))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag)
                .addProcessor(panelsFrames)
                .build();

        PanelsCameraStream.INSTANCE.startStream(panelsFrames, 15);

        register();
    }

    @Override
    public void periodic() {
        updateFilteredRPM();
        updateTurretAngle();
        if (voltageTimer.seconds() >= CHECK_VOLTAGE_TIME) {
            setBatteryVoltage(battery.getVoltage());
            voltageTimer.reset();
        }

        telemetry.addLine("");
        telemetry.addLine("Scoring");
        telemetry.addData("Camera bearing", getBearing());
        telemetry.addData("Turret Encoder Angle", getPollenTurretAngleDegrees());
        telemetry.addData("Target Turret Angle", getTargetPollenTurretAngleDegrees());
        telemetry.addData("Pollen shooter RPM", getPollenShooterRPM());
        telemetry.addData("Pollen shooter target", getPollenShooterTargetRPM());
        telemetry.addData("Hood Pos", getHoodPosition());
        telemetry.addData("Angle to Target", getAngleToTarget());
        telemetry.addData("Distance to Target", getDistanceToTarget());
        telemetry.addLine("Position");
        telemetry.addData("CurrX", getCurrX());
        telemetry.addData("CurrY", getCurrY());
        telemetry.addData("CurrHeading", getCurrHeading());
    }

    public void setPollenShooterTargetRPM(double target) { targetMotorRPM = target; }
    public double getPollenShooterTargetRPM() { return targetMotorRPM; }
    public double getPollenShooterRPM() {
        return filteredRpm;
    }

    public void setPollenTurretShooterPower(double power) {
        leftPollenTurretMotor.setPower(power);
        rightPollenTurretMotor.setPower(power);
    }

    public void setPollenTurretServoPower(double power) {
        pollenTurretServo.setPower(power);
    }

    private double getPollenTurretMotorRawRPM() {
        double ticksPerSecond = leftPollenTurretMotor.getVelocity();
        if (REVERSE_TURRET_MOTOR_ENCODER_DIRECTION) ticksPerSecond *= -1;
        return (ticksPerSecond * 60) / 28.0;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }
    private void setBatteryVoltage(double voltage) {
        this.batteryVoltage = voltage;
    }
    public Double getBearing() {
        List<AprilTagDetection> detections = aprilTag.getDetections();

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {

                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                if (clusterDet.metadata != null) {

                    if (!clusterDet.metadata.name.startsWith(TEAM)) {
                        continue;
                    }

                    if (POLLEN_TURRET_CAMERA_REVERSED) return -clusterDet.ftcPose.bearing;
                    return clusterDet.ftcPose.bearing;
                }
            }
        }

        return 361.0;
    }

    public void setHoodPosition(double position) {
        hoodServo.setPosition(position);
    }

    public double getHoodPosition() {
        return hoodServo.getPosition();
    }

    private void updateTurretAngle() {
        double voltage = pollenTurretEncoder.getVoltage();
        double rawDegrees = ((voltage / 3.3) * 360.0) - 180.0;

        if (firstEncoderRead) {
            lastRawEncoderDeg = rawDegrees;
            firstEncoderRead = false;
        }

        double delta = rawDegrees - lastRawEncoderDeg;
        if (delta > 180.0) {
            encoderRotations--;
        } else if (delta < -180.0) {
            encoderRotations++;
        }
        lastRawEncoderDeg = rawDegrees;

        int reverse = REVERSE_TURRET_ENCODER_DIRECTION ? -1 : 1;
        continuousTurretAngle = reverse * (rawDegrees + (encoderRotations * 360.0)) * ENCODER_TO_TURRET_RATIO;
    }

    public double getPollenTurretAngleDegrees() {
        return continuousTurretAngle;
    }

    public double getTargetPollenTurretAngleDegrees() {
        return targetTurretAngle;
    }

    public void setTargetPollenTurretAngleDegrees(double angle) {
        targetTurretAngle = angle;
    }

    private void updateFilteredRPM() {
        if (firstShooterUpdate) {
            filteredRpm = getPollenTurretMotorRawRPM();
            firstShooterUpdate = false;
        }
        filteredRpm += Range.clip(POLLEN_SHOOTER_RPM_FILTER, 0.01, 1) * (getPollenTurretMotorRawRPM() - filteredRpm);
    }

    public void setPosition(Pose position) { // x, y, heading
        currX = position.x();
        currY = position.y();
        currHeading = convertHeading(Math.toDegrees(position.heading()));
    }

    public double getCurrX() {
        return currX;
    }

    public double getCurrY() {
        return currY;
    }

    public double getCurrHeading() {
        return currHeading;
    }

    private double convertHeading(double beforeDegrees) {
        double after = 90.0 - beforeDegrees;

        while (after > 180.0) {
            after -= 360.0;
        }
        while (after <= -180.0) {
            after += 360.0;
        }

        return after;
    }

    public void setAngleToTarget(double xDiff, double yDiff) {
        angleToTarget = Math.toDegrees(Math.atan2(xDiff, yDiff));
    }

    public double getAngleToTarget() {
        return angleToTarget;
    }

    public void setDistanceToTarget(double xDiff, double yDiff) {
        distanceToTarget = Math.sqrt(Math.pow(xDiff, 2) + Math.pow(yDiff, 2));
    }

    public double getDistanceToTarget() {
        return distanceToTarget;
    }

    public void stopCamera() {
        PanelsCameraStream.INSTANCE.stopStream();
        pollenTurretCamera.close();
    }
}
package org.firstinspires.ftc.teamcode.game.tests.isolatedTests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="Limelight Test", group="Tests")
public class LimelightTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        ElapsedTime elapsedTime = new ElapsedTime();
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();
        boolean seeRobot = false;
        boolean telem = false;
        elapsedTime.reset();

        waitForStart();
        while (opModeIsActive()) {
            LLResult latestResult = limelight.getLatestResult();
            if (latestResult.getTa() >= 0.2) {
                seeRobot = true;
                elapsedTime.reset();
            } else {
                seeRobot = false;
            }
            if (seeRobot || elapsedTime.seconds() <= 0.15) {
                telem = true;
            }
            telemetry.addData("Can see robot", telem);
            telemetry.update();
        }
    }
}

package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class LimelightFetchNotify extends OpMode {

    private Limelight3A limelight;

    @Override
    public void init (){
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0); // whichever pipeline number you set up for yellow
        limelight.start();
    }

    @Override
    public void loop (){
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            telemetry.addData("Spotted", "yes");
        } else {
            telemetry.addData("Spotted", "no");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}

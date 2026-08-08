package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class FollowBallRotation extends OpMode {
    private Limelight3A limelight;

    // m0 = front right, m1 = back right, m2 = back left, m3 = front left
    private DcMotor m0, m1, m2, m3;

    // Tuning constant - how aggressively the robot turns based on offset
    private static final double kP = 0.03;
    private static final double MIN_POWER = 0.1;   // minimum power to overcome friction
    private static final double MAX_POWER = 0.5;   // cap turning speed for safety

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        m0 = hardwareMap.get(DcMotor.class, "m0"); // front right
        m1 = hardwareMap.get(DcMotor.class, "m1"); // back right
        m2 = hardwareMap.get(DcMotor.class, "m2"); // back left
        m3 = hardwareMap.get(DcMotor.class, "m3"); // front left

        // Reverse right side motors (standard for Mecanum drivetrains)
        // If your robot turns the wrong way, try removing/swapping these two lines
        m0.setDirection(DcMotor.Direction.REVERSE); // front right
        m1.setDirection(DcMotor.Direction.REVERSE); // back right
    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double tx = result.getTx(); // horizontal offset in degrees

            double turnPower = tx * kP;

            // Clip to max power
            turnPower = Math.max(-MAX_POWER, Math.min(MAX_POWER, turnPower));

            // Apply minimum power so it actually moves when offset is small but nonzero
            if (Math.abs(turnPower) > 0.01 && Math.abs(turnPower) < MIN_POWER) {
                turnPower = Math.copySign(MIN_POWER, turnPower);
            }

            rotate(turnPower);

            telemetry.addData("Spotted", "yes");
            telemetry.addData("tx", tx);
            telemetry.addData("Turn Power", turnPower);
        } else {
            rotate(0); // stop turning if ball isn't visible
            telemetry.addData("Spotted", "no");
        }

        telemetry.update();
    }

    // Positive power = turn right (clockwise), negative = turn left
    private void rotate(double power) {
        m3.setPower(-power);   // front left
        m2.setPower(-power);   // back left
        m0.setPower(power);  // front right
        m1.setPower(power);  // back right
    }

    @Override
    public void stop() {
        rotate(0);
        limelight.stop();
    }
}

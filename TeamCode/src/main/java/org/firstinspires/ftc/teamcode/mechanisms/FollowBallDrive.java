package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class FollowBallDrive extends OpMode {
    private Limelight3A limelight;

    // m0 = front right, m1 = back right, m2 = back left, m3 = front left
    private DcMotor m0, m1, m2, m3;

    // ----- Rotation (turning) tuning -----
    private static final double TURN_kP = 0.03;
    private static final double TURN_MIN_POWER = 0.1;
    private static final double TURN_MAX_POWER = 0.4;

    // ----- Forward/back (distance) tuning -----
    // TARGET_AREA is the "ta" value we want to end up at (i.e. how close = "close enough")
    // Increase this if you want the robot to stop farther away, decrease to get closer.
    private static final double TARGET_AREA = 0.065;   // percent
    private static final double DRIVE_kP = 2.0;
    private static final double DRIVE_MIN_POWER = 0.1;
    private static final double DRIVE_MAX_POWER = 0.4;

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
        m0.setDirection(DcMotor.Direction.REVERSE); // front right
        m1.setDirection(DcMotor.Direction.REVERSE); // back right
    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double tx = result.getTx(); // horizontal offset in degrees
            double ta = result.getTa(); // target area (percent of image) - proxy for distance

            // --- Turning power (same as before) ---
            double turnPower = tx * TURN_kP;
            turnPower = clip(turnPower, TURN_MAX_POWER);
            turnPower = applyMinPower(turnPower, TURN_MIN_POWER);

            // --- Forward power ---
            // If ta is smaller than target, ball is far -> drive forward (positive)
            // If ta is larger than target, ball is too close -> drive backward (negative)
            double areaError = TARGET_AREA - ta;
            double drivePower = areaError * DRIVE_kP;
            drivePower = clip(drivePower, DRIVE_MAX_POWER);
            drivePower = applyMinPower(drivePower, DRIVE_MIN_POWER);

            // If we're within a small tolerance of the target area, stop driving forward/back
            if (Math.abs(areaError) < 0.02) {
                drivePower = 0;
            }

            driveAndTurn(drivePower, turnPower);

            telemetry.addData("Spotted", "yes");
            telemetry.addData("tx", tx);
            telemetry.addData("ta", ta);
            telemetry.addData("Turn Power", turnPower);
            telemetry.addData("Drive Power", drivePower);
        } else {
            driveAndTurn(0, 0);
            telemetry.addData("Spotted", "no");
        }

        telemetry.update();
    }

    // drivePower: positive = forward, negative = backward
    // turnPower: positive = turn right, negative = turn left
    private void driveAndTurn(double drivePower, double turnPower) {
        double frontLeftPower  = drivePower - turnPower;
        double backLeftPower   = drivePower - turnPower;
        double frontRightPower = drivePower + turnPower;
        double backRightPower  = drivePower + turnPower;

        // Normalize so no value exceeds 1.0 in magnitude
        double max = Math.max(1.0, Math.max(
                Math.abs(frontLeftPower), Math.max(
                        Math.abs(backLeftPower), Math.max(
                                Math.abs(frontRightPower), Math.abs(backRightPower)))));

        m3.setPower(frontLeftPower / max);   // front left
        m2.setPower(backLeftPower / max);    // back left
        m0.setPower(frontRightPower / max);  // front right
        m1.setPower(backRightPower / max);   // back right
    }

    private double clip(double value, double maxMagnitude) {
        return Math.max(-maxMagnitude, Math.min(maxMagnitude, value));
    }

    private double applyMinPower(double power, double minPower) {
        if (Math.abs(power) > 0.01 && Math.abs(power) < minPower) {
            return Math.copySign(minPower, power);
        }
        return power;
    }

    @Override
    public void stop() {
        driveAndTurn(0, 0);
        limelight.stop();
    }
}

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@TeleOp(name = "Transfer Calibration")
public class TransferCalibration extends LinearOpMode {
    private Servo sTransf1, sTransf2, sGate;
    private DigitalChannel magnSen;

    private static final double[] POSITIONS = {
            0.11650, 0.23275, 0.34200, 0.44625,
            0.55850, 0.66675, 0.77625, 0.88725
    };
    private static final double LOADING_ANGLE = 30.0;
    private static final int LOADING_DIRECTION = 1;
    private static final double TRIGGER_THRESHOLD = 0.10;
    private static final double GATE_STEP = 0.10;
    private int currentPosition = 0;
    private double transferTarget, gatePosition;

    @Override
    public void runOpMode() {
        sTransf1 = hardwareMap.get(Servo.class, "sTransf1");
        sTransf2 = hardwareMap.get(Servo.class, "sTransf2");
        sGate = hardwareMap.get(Servo.class, "sGate");
        magnSen = hardwareMap.get(DigitalChannel.class, "magnSen");
        magnSen.setMode(DigitalChannel.Mode.INPUT);
        sTransf1.setDirection(Servo.Direction.FORWARD);
        sTransf2.setDirection(Servo.Direction.FORWARD);
        sGate.setDirection(Servo.Direction.FORWARD);
        telemetry.addLine("Ready: 8 saved positions");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        moveTransfer(POSITIONS[0]);
        gatePosition = sGate.getPosition();
        boolean lastA = false, lastRB = false, lastLB = false;
        boolean lastUp = gamepad1.dpad_up, lastDown = gamepad1.dpad_down;
        while (opModeIsActive()) {
            boolean loading = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            if (!loading) {
                if (gamepad1.a && !lastA) currentPosition = 0;
                else if (gamepad1.right_bumper && !lastRB)
                    currentPosition = Math.min(POSITIONS.length - 1, currentPosition + 1);
                else if (gamepad1.left_bumper && !lastLB)
                    currentPosition = Math.max(0, currentPosition - 1);
            }
            if (gamepad1.dpad_up && !lastUp) moveGate(GATE_STEP);
            else if (gamepad1.dpad_down && !lastDown) moveGate(-GATE_STEP);
            double normal = POSITIONS[currentPosition];
            moveTransfer(normal + (loading ? loadingOffset() : 0.0));
            lastA = gamepad1.a;
            lastRB = gamepad1.right_bumper;
            lastLB = gamepad1.left_bumper;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            telemetry.addData("Mode", loading ? "LOADING" : "NORMAL");
            telemetry.addData("Transfer position", "%d / %d", currentPosition + 1, POSITIONS.length);
            telemetry.addData("Normal position", "%.5f", normal);
            telemetry.addData("Transfer target", "%.5f", transferTarget);
            telemetry.addData("sTransf1 commanded", "%.5f", sTransf1.getPosition());
            telemetry.addData("sTransf2 commanded", "%.5f", sTransf2.getPosition());
            telemetry.addData("Magnet detected", !magnSen.getState());
            telemetry.addData("Gate commanded", "%.5f", gatePosition);
            telemetry.addData("L2", "%.2f", gamepad1.left_trigger);
            telemetry.update();
            idle();
        }
    }

    private double loadingOffset() {
        int i = currentPosition;
        int neighbor = i + LOADING_DIRECTION;
        if (neighbor < 0 || neighbor >= POSITIONS.length) neighbor = i - LOADING_DIRECTION;
        double spacing = Math.abs(POSITIONS[neighbor] - POSITIONS[i]);
        return spacing * LOADING_ANGLE / 90.0 * LOADING_DIRECTION;
    }

    private void moveTransfer(double target) {
        transferTarget = Math.max(0.0, Math.min(1.0, target));
        sTransf1.setPosition(transferTarget);
        sTransf2.setPosition(transferTarget);
    }

    private void moveGate(double delta) {
        if (Double.isNaN(gatePosition) || gatePosition < 0 || gatePosition > 1) {
            telemetry.addLine("Gate reference unknown; calibrate before moving.");
            return;
        }
        gatePosition = Math.round(Math.max(0.0, Math.min(1.0, gatePosition + delta)) * 100000.0) / 100000.0;
        sGate.setPosition(gatePosition);
    }
}

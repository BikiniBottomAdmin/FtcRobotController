package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(
        name = "Transfer Test",
        group = "Driven By Design"
)
public class newrobot extends LinearOpMode {

    // =====================================================
    // HARDWARE
    // =====================================================

    private CRServo transferServo;
    private Servo lifterServo;
    private DigitalChannel reedSwitch;
    private DcMotorEx mPollen;
    private DcMotorEx mFeeder;

    // =====================================================
    // TRANSFER SETTINGS
    // =====================================================

    private static final double FAST_POWER = 0.50;
    private static final double SLOW_POWER = 0.15;

    private static final double FAST_TIME_MS = 250.0;
    private static final double TIMEOUT_MS = 3000.0;

    private static final double SETTLE_TIME_MS = 150.0;

    // =====================================================
    // LIFTER SETTINGS
    // =====================================================

    private static final double LIFTER_DOWN = 1.00;
    private static final double LIFTER_UP = 0.50;

    private static final double LIFTER_UP_TIME_MS = 300.0;
    private static final double LIFTER_DOWN_TIME_MS = 300.0;

    // =====================================================
    // SHOOTER SETTINGS
    // =====================================================

    private static final double SHOOTER_TARGET_RPM = 4000.0;
    private static final double SHOOTER_NOMINAL_MAX_RPM = 6000.0;
    // goBILDA 6000 RPM motor encoder resolution.
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TRIGGER_THRESHOLD = 0.10;
    private static final double SHOOTER_RPM_TOLERANCE = 100.0;

    // =====================================================
    // FEEDER SETTINGS
    // =====================================================

    private static final double FEEDER_TARGET_RPM = 5000.0;
    private static final double FEEDER_TICKS_PER_REV = 28.0;
    private static final double FEEDER_TRIGGER_THRESHOLD = 0.10;
    private static final double FEEDER_NOMINAL_MAX_RPM = 6000.0;

    // =====================================================
    // SYSTEM STATES
    // =====================================================

    private enum TransferState {
        IDLE,
        ROTATING,
        SETTLING,
        LIFTING,
        RETURNING,
        TIMEOUT,
        MISALIGNED
    }

    private TransferState state = TransferState.IDLE;

    private boolean leftMagnet = false;
    private boolean lastCross = false;

    private final ElapsedTime transferTimer =
            new ElapsedTime();

    private final ElapsedTime lifterTimer =
            new ElapsedTime();

    @Override
    public void runOpMode() {

        // =================================================
        // HARDWARE MAP
        // =================================================

        transferServo = hardwareMap.get(
                CRServo.class, "SSpin");

        lifterServo = hardwareMap.get(
                Servo.class, "lifterServo");

        reedSwitch = hardwareMap.get(
                DigitalChannel.class, "reedSwitch");

        mPollen = hardwareMap.get(
                DcMotorEx.class, "mPollen");

        mFeeder = hardwareMap.get(DcMotorEx.class, "mFeeder");

        reedSwitch.setMode(
                DigitalChannel.Mode.INPUT);

        // =================================================
        // SHOOTER MOTOR SETUP
        // =================================================

        mPollen.setDirection(
                DcMotor.Direction.REVERSE);

        mPollen.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        mPollen.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        // =================================================
        // FEEDER MOTOR SETUP
        // =================================================

        mFeeder.setDirection(DcMotor.Direction.FORWARD);
        mFeeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        mFeeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        mFeeder.setPower(0.0);

        // =================================================
        // SAFE START
        // =================================================

        transferServo.setPower(0.0);

        lifterServo.setPosition(LIFTER_DOWN);

        mPollen.setPower(0.0);

        telemetry.addLine("Transfer and Lifter Ready");
        telemetry.addLine("Shooter Ready");
        telemetry.addLine("Cross = Advance and Lift");
        telemetry.addLine("Circle = Stop and Lower");
        telemetry.addLine("Right Trigger = Shooter");
        telemetry.addLine("Left Trigger = Feeder");
        telemetry.update();

        double ticksPerRev = SHOOTER_TICKS_PER_REV > 0
                ? SHOOTER_TICKS_PER_REV
                : mPollen.getMotorType().getTicksPerRev();
        double maxRPM = mPollen.getMotorType().getMaxRPM();
        boolean shooterConfigured = ticksPerRev > 0
                && SHOOTER_TARGET_RPM > 0 && SHOOTER_TARGET_RPM <= SHOOTER_NOMINAL_MAX_RPM;

        boolean feederConfigured = FEEDER_TICKS_PER_REV > 0
                && FEEDER_TARGET_RPM > 0
                && FEEDER_TARGET_RPM <= FEEDER_NOMINAL_MAX_RPM;

        waitForStart();

        // =================================================
        // MAIN LOOP
        // =================================================

        while (opModeIsActive()) {

            boolean magnetDetected =
                    !reedSwitch.getState();

            boolean crossPressed =
                    gamepad1.cross;

            boolean circlePressed =
                    gamepad1.circle;

            boolean newCrossPress =
                    crossPressed && !lastCross;

            // =============================================
            // SHOOTER CONTROL
            // =============================================

            double targetRPM = shooterConfigured
                    && gamepad1.right_trigger > SHOOTER_TRIGGER_THRESHOLD
                    ? SHOOTER_TARGET_RPM : 0.0;

            if (targetRPM > 0) {
                mPollen.setVelocity(targetRPM * ticksPerRev / 60.0);
            } else {
                mPollen.setPower(0.0);
            }

            double shooterVelocity = mPollen.getVelocity();
            double shooterRPM = ticksPerRev > 0
                    ? shooterVelocity * 60.0 / ticksPerRev : 0.0;
            double rpmError = targetRPM - shooterRPM;
            boolean shooterReady = targetRPM > 0
                    && Math.abs(rpmError) <= SHOOTER_RPM_TOLERANCE;

            // =============================================
            // FEEDER CONTROL
            // =============================================

            double feederTargetRPM = feederConfigured
                    && gamepad1.left_trigger > FEEDER_TRIGGER_THRESHOLD
                    ? FEEDER_TARGET_RPM : 0.0;
            if (feederTargetRPM > 0) {
                mFeeder.setVelocity(feederTargetRPM * FEEDER_TICKS_PER_REV / 60.0);
            } else {
                mFeeder.setPower(0.0);
            }
            double feederRPM = mFeeder.getVelocity() * 60.0 / FEEDER_TICKS_PER_REV;

            // =============================================
            // MANUAL STOP
            // =============================================

            if (circlePressed) {

                transferServo.setPower(0.0);

                lifterServo.setPosition(LIFTER_DOWN);

                lifterTimer.reset();

                state = TransferState.RETURNING;
            }

            // =============================================
            // START TRANSFER
            // =============================================

            if (newCrossPress
                    && state == TransferState.IDLE
                    && !circlePressed) {

                leftMagnet = !magnetDetected;

                transferTimer.reset();

                state = TransferState.ROTATING;
            }

            // =============================================
            // TRANSFER AND LIFTER CONTROL
            // =============================================

            switch (state) {

                case IDLE:

                    transferServo.setPower(0.0);

                    break;

                case ROTATING:

                    double elapsed =
                            transferTimer.milliseconds();

                    // Leave the starting magnet

                    if (!magnetDetected) {

                        leftMagnet = true;
                    }

                    // Stop at the next magnet

                    if (leftMagnet && magnetDetected) {

                        transferServo.setPower(0.0);

                        lifterTimer.reset();

                        state = TransferState.SETTLING;

                    } else if (elapsed >= TIMEOUT_MS) {

                        transferServo.setPower(0.0);

                        state = TransferState.TIMEOUT;

                    } else if (elapsed < FAST_TIME_MS) {

                        transferServo.setPower(FAST_POWER);

                    } else {

                        transferServo.setPower(SLOW_POWER);
                    }

                    break;

                case SETTLING:

                    transferServo.setPower(0.0);

                    // Make sure the transfer has stopped

                    if (lifterTimer.milliseconds()
                            >= SETTLE_TIME_MS) {

                        if (magnetDetected) {

                            // Raise lifter immediately

                            lifterServo.setPosition(LIFTER_UP);

                            lifterTimer.reset();

                            state = TransferState.LIFTING;

                        } else {

                            // Magnet overshot the sensor
                            // Do not lift when misaligned

                            state = TransferState.MISALIGNED;
                        }
                    }

                    break;

                case LIFTING:

                    transferServo.setPower(0.0);

                    // Lower if alignment is lost

                    if (!magnetDetected
                            || lifterTimer.milliseconds()
                            >= LIFTER_UP_TIME_MS) {

                        lifterServo.setPosition(LIFTER_DOWN);

                        lifterTimer.reset();

                        state = TransferState.RETURNING;
                    }

                    break;

                case RETURNING:

                    transferServo.setPower(0.0);

                    // Wait until lifter has returned

                    if (lifterTimer.milliseconds()
                            >= LIFTER_DOWN_TIME_MS) {

                        state = TransferState.IDLE;
                    }

                    break;

                case TIMEOUT:

                case MISALIGNED:

                    transferServo.setPower(0.0);

                    lifterServo.setPosition(LIFTER_DOWN);

                    // Press Circle to reset

                    break;
            }

            // =============================================
            // BUTTON MEMORY
            // =============================================

            lastCross = crossPressed;

            // =============================================
            // TELEMETRY
            // =============================================

            telemetry.addLine("=== TRANSFER ===");

            telemetry.addData(
                    "State", state);

            telemetry.addData(
                    "Magnet Detected", magnetDetected);

            telemetry.addData(
                    "Transfer Power",
                    "%.2f",
                    transferServo.getPower());

            telemetry.addLine("");

            telemetry.addLine("=== LIFTER ===");
            if (state == TransferState.MISALIGNED) {
                telemetry.addLine("Lifter blocked: magnet lost after stopping. Press Circle to reset.");
            }
            if (state == TransferState.TIMEOUT) {
                telemetry.addLine("Lifter blocked: next magnet not found.");
            }

            telemetry.addData(
                    "Lifter Target Position",
                    "%.2f",
                    lifterServo.getPosition());

            telemetry.addData(
                    "Lifter Timer",
                    "%.0f ms",
                    lifterTimer.milliseconds());

            telemetry.addLine("");

            telemetry.addLine("=== SHOOTER ===");

            telemetry.addData(
                    "Right Trigger",
                    "%.2f",
                    gamepad1.right_trigger);

            telemetry.addData(
                    "Shooter Power",
                    "%.2f",
                    mPollen.getPower());

            telemetry.addLine("");

            telemetry.addLine("Cross = Advance and Lift");
            telemetry.addLine("Circle = Stop / Reset");
            telemetry.addLine("Right Trigger = Shooter");

            telemetry.addData("Target RPM", "%.0f", targetRPM);
            telemetry.addData("Actual RPM", "%.0f", shooterRPM);
            telemetry.addData("RPM Error", "%.0f", rpmError);
            telemetry.addData("Shooter Ready", shooterReady);
            telemetry.addData("Configured Max RPM", "%.0f", maxRPM);
            telemetry.addData("Shooter Enabled", shooterConfigured);
            if (Math.abs(maxRPM - SHOOTER_NOMINAL_MAX_RPM) > 100) {
                telemetry.addLine("Warning: verify configured motor type.");
            }
            telemetry.addData("Encoder Ticks/Rev", "%.2f", ticksPerRev);
            if (!shooterConfigured) {
                telemetry.addLine("Shooter disabled: check encoder resolution and target RPM");
            }

            telemetry.addLine("=== FEEDER ===");
            telemetry.addData("Left Trigger", "%.2f", gamepad1.left_trigger);
            telemetry.addData("Feeder Target RPM", "%.0f", feederTargetRPM);
            telemetry.addData("Feeder Actual RPM", "%.0f", feederRPM);
            telemetry.addData("Feeder Enabled", feederConfigured);
            telemetry.update();

            idle();
        }

        // =================================================
        // SAFE STOP
        // =================================================

        transferServo.setPower(0.0);

        lifterServo.setPosition(LIFTER_DOWN);

        mPollen.setVelocity(0.0);
        mPollen.setPower(0.0);
        mFeeder.setVelocity(0.0);
        mFeeder.setPower(0.0);
    }
}

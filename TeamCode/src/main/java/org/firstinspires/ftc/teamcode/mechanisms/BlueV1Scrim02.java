package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * v2_scrim_01 + Limelight AprilTag auto-align.
 *
 * NEW: HOLD gamepad1 L1 (left bumper) -> robot auto-turns to face the
 *      AprilTags while you keep control of driving/strafing. Release L1
 *      for manual control. Distance to the tags is shown in telemetry.
 *
 * Everything else is unchanged from v2_scrim_01.
 */
@TeleOp(
        name = "BlueV1Scrim02",
        group = "Driven By Design"
)

public class BlueV1Scrim02 extends LinearOpMode {

    // =========================================================
    // DRIVE MOTORS
    // =========================================================

    private DcMotor frontRight;
    private DcMotor backRight;
    private DcMotor frontLeft;
    private DcMotor backLeft;

    // =========================================================
    // SHOOTER / FEEDER
    // =========================================================

    private DcMotorEx shooter;
    private DcMotor feeder;

    // =========================================================
    // GATES
    // =========================================================

    private Servo Psrvo;
    private Servo Nsrvo;

    private static final double POLLEN_GATE_CLOSED = 0.00;
    private static final double POLLEN_GATE_OPEN = 0.30;

    private static final double NECTAR_GATE_CLOSED = 1.00;
    private static final double NECTAR_GATE_OPEN = 0.70;

    // =========================================================
    // FEEDER FENCE
    // =========================================================

    private ServoImplEx fence;

    private static final double FENCE_UP_POSITION = 0.25;

    private static final double FENCE_POWER_TIME_MS = 500.0;

    private boolean fenceMoveActive = false;
    private boolean lastDpadUp = false;

    private final ElapsedTime fenceTimer =
            new ElapsedTime();

    // =========================================================
    // READY LIGHT
    // =========================================================

    private Servo rgb;

    private static final double LIGHT_OFF_POSITION = 0.20;
    private static final double LIGHT_READY_POSITION = 0.40;

    // =========================================================
    // PINPOINT
    // =========================================================

    private GoBildaPinpointDriver pinpoint;

    // =========================================================
    // FEEDER
    // =========================================================

    private static final double FEEDER_POWER = 1.00;

    // =========================================================
    // SHOOTER
    // =========================================================

    private static final double SHOOTER_TICKS_PER_REV = 28.0;

    private double shooterTargetRPM = 3180.0;

    private static final double SHOOTER_RPM_STEP = 50.0;

    // =========================================================
    // SHOOTER VELOCITY PIDF (tune these to stabilize the RPM)
    //
    // Starting values come from the max speed of the motor:
    //   F = 32767 / max ticks per second
    //   P = 10 * F  (higher P = reaches the target speed faster,
    //                too high = the speed swings back and forth)
    //   I = 0
    //   D = 0
    //
    // SHOOTER_MAX_TICKS_PER_SEC assumes a 6000 RPM motor at
    // 28 ticks per rev (6000 / 60 * 28 = 2800). Change it if
    // your shooter motor is different.
    // =========================================================

    private static final double SHOOTER_MAX_TICKS_PER_SEC = 2800.0;

    private static final double SHOOTER_F =
            32767.0 / SHOOTER_MAX_TICKS_PER_SEC;

    private static final double SHOOTER_P = 10.0 * SHOOTER_F;

    private static final double SHOOTER_I = 0.0;

    private static final double SHOOTER_D = 0.0;

    // =========================================================
    // SHOOTER READY / GATE DELAY
    // =========================================================

    private static final double GATE_OPEN_DELAY_MS = 500.0;

    // "At speed" means within this many RPM of the target. A well-tuned
    // shooter settles right at (or just under) the target instead of
    // overshooting past it, so it needs a small window to count as ready.
    private static final double SHOOTER_READY_TOLERANCE_RPM = 100.0;

    private boolean targetReachedOnce = false;

    private final ElapsedTime gateDelayTimer =
            new ElapsedTime();

    private boolean gatesLatchedOpen = false;

    // Pollen shoots first. Nectar opens this long AFTER the pollen gate opens.
    private static final double NECTAR_OPEN_DELAY_MS = 2000.0;

    private final ElapsedTime nectarDelayTimer =
            new ElapsedTime();

    // =========================================================
    // R1 REJECT SEQUENCE
    // =========================================================

    private static final double REJECT_TIME_MS = 500.0;
    private static final double FEED_TIME_MS = 1500.0;

    private static final double TOTAL_REJECT_SEQUENCE_MS =
            REJECT_TIME_MS + FEED_TIME_MS;

    private boolean rejectSequenceActive = false;
    private boolean lastR1 = false;

    private final ElapsedTime rejectTimer =
            new ElapsedTime();

    // =========================================================
    // LIMELIGHT / APRILTAG AUTO-ALIGN
    // =========================================================

    private Limelight3A limelight;

    private static final String LIMELIGHT_NAME = "limelight";
    private static final int LIMELIGHT_PIPELINE = 0;

    // Auto-turn tuning
    private static final double TURN_KP = 0.025;        // power per degree of error
    private static final double TURN_MIN_POWER = 0.06;  // minimum power so it actually moves
    private static final double TURN_MAX_POWER = 0.50;  // cap on auto-turn speed
    private static final double ALIGN_DEADBAND_DEG = 1.0;

    // Distance (trig method) - measure on your robot/field, INCHES and DEGREES
    private static final double CAMERA_HEIGHT_IN = 12.0; // lens height above floor
    private static final double CAMERA_ANGLE_DEG = 40.0; // camera tilt up from horizontal
    private static final double TAG_HEIGHT_IN = 48.0;    // center of tag above floor

    // Only use these tag IDs. Put your target's tag IDs here,
    // or leave empty ( new int[]{} ) to accept any tag.
    // BLUE alliance: the robot only sees these AprilTag IDs.
    // Every other tag is ignored (alignment, distance and shooter speed).
    private static final int[] TARGET_IDS = {38, 39, 40, 41, 42, 43, 44, 45};

    private boolean tagsVisible = false;
    private int tagCount = 0;
    private double avgTx = 0.0;           // + = tags are to the right
    private double distanceTrigIn = 0.0;
    private double distancePoseIn = 0.0;          // average of the visible tags (used for shooter RPM)
    private double distancePoseMedianIn = 0.0;    // median of the visible tags (display only)
    private double distancePoseClosestIn = 0.0;   // closest visible tag (display only)
    private int closestTagId = -1;                // ID number of the closest visible tag

    // One-press auto-align state
    private boolean autoAlignActive = false;
    private boolean lastL1 = false;
    private String alignStatus = "idle";

    private static final double ALIGN_TIMEOUT_MS = 3000.0;        // give up after 3 sec
    private static final double CANCEL_STICK_THRESHOLD = 0.20;    // right stick cancels

    private final ElapsedTime alignTimer =
            new ElapsedTime();

    // =========================================================
    // AUTO SHOOTER RPM FROM DISTANCE
    // =========================================================

    // true  = shooter RPM follows the Limelight distance table
    // false = manual only (Square = -50 RPM, Circle = +50 RPM)
    private static final boolean AUTO_RPM_ENABLED = true;

    // {distance in inches, shooter RPM}  -- keep sorted, smallest distance first.
    // The RPM between two points is blended (linear interpolation).

    // These are 3D pose distances (straight line from the camera to the tags).

    private static final double[][] RPM_TABLE_POSE = {
            {59.5, 3180.0},
            {77.0, 3080.0},
            {81.0, 3230.0}
    };

    @Override
    public void runOpMode() {

        // =====================================================
        // HARDWARE MAP
        // =====================================================

        frontRight = hardwareMap.get(
                DcMotor.class, "FRmtr");

        backRight = hardwareMap.get(
                DcMotor.class, "BRmtr");

        frontLeft = hardwareMap.get(
                DcMotor.class, "FLmtr");

        backLeft = hardwareMap.get(
                DcMotor.class, "BLmtr");

        shooter = hardwareMap.get(
                DcMotorEx.class, "SHOOTmtr");

        feeder = hardwareMap.get(
                DcMotor.class, "FEEDmtr");

        Psrvo = hardwareMap.get(
                Servo.class, "Psrvo");

        Nsrvo = hardwareMap.get(
                Servo.class, "Nsrvo");

        fence = (ServoImplEx) hardwareMap.get(
                Servo.class, "fence");

        rgb = hardwareMap.get(
                Servo.class, "rgb");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "ppoc");

        limelight = hardwareMap.get(
                Limelight3A.class, LIMELIGHT_NAME);

        // =====================================================
        // PINPOINT SETUP
        // =====================================================

        pinpoint.setOffsets(
                -70.0,
                -170.0,
                DistanceUnit.MM
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver
                        .GoBildaOdometryPods
                        .goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        pinpoint.resetPosAndIMU();

        // =====================================================
        // LIMELIGHT SETUP
        // =====================================================

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        // =====================================================
        // MOTOR DIRECTIONS
        // =====================================================

        frontLeft.setDirection(
                DcMotor.Direction.REVERSE);

        backLeft.setDirection(
                DcMotor.Direction.REVERSE);

        frontRight.setDirection(
                DcMotor.Direction.FORWARD);

        backRight.setDirection(
                DcMotor.Direction.FORWARD);

        shooter.setDirection(
                DcMotor.Direction.REVERSE);

        // =====================================================
        // SHOOTER MODE
        // =====================================================

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setVelocityPIDFCoefficients(
                SHOOTER_P,
                SHOOTER_I,
                SHOOTER_D,
                SHOOTER_F
        );

        // =====================================================
        // ZERO POWER BEHAVIOR
        // =====================================================

        frontLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        feeder.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        // =====================================================
        // SAFE START
        // =====================================================

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);

        feeder.setPower(0.0);
        shooter.setPower(0.0);

        closeBothGates();

        rgb.setPosition(LIGHT_OFF_POSITION);

        // =====================================================
        // BUTTON MEMORY
        // =====================================================

        boolean lastOptions = false;

        boolean lastSquare = false;
        boolean lastCircle = false;

        double headingOffset = 0.0;

        // =====================================================
        // READY SCREEN
        // =====================================================

        telemetry.addLine("BlueV1Scrim02 Ready");
        telemetry.addLine("");

        telemetry.addData(
                "Shooter Default",
                "%.0f RPM",
                shooterTargetRPM
        );

        telemetry.addLine("Square = -50 RPM");
        telemetry.addLine("Circle = +50 RPM");

        telemetry.addLine("");

        telemetry.addLine("L2 = Feeder");
        telemetry.addLine("R2 = Shoot");
        telemetry.addLine("R1 = Reject");
        telemetry.addLine("L1 (hold) = Auto-turn to AprilTags");

        telemetry.addLine("");

        telemetry.addLine("D-pad UP = Raise Fence");
        telemetry.addLine("Fence powered for 0.5 sec only");

        telemetry.update();

        waitForStart();

        // =====================================================
        // INITIAL FENCE UP COMMAND
        // =====================================================

        startFenceUpSequence();

        // =====================================================
        // MAIN LOOP
        // =====================================================

        while (opModeIsActive()) {

            // =================================================
            // FENCE CONTROL
            // =================================================

            boolean dpadUp = gamepad1.dpad_up;

            boolean newDpadUpPress =
                    dpadUp && !lastDpadUp;

            if (newDpadUpPress) {

                startFenceUpSequence();
            }

            if (fenceMoveActive
                    && fenceTimer.milliseconds()
                    >= FENCE_POWER_TIME_MS) {

                fence.setPwmDisable();

                fenceMoveActive = false;
            }

            lastDpadUp = dpadUp;

            // =================================================
            // PINPOINT
            // =================================================

            pinpoint.update();

            Pose2D pose = pinpoint.getPosition();

            double rawHeading =
                    pose.getHeading(AngleUnit.RADIANS);

            // =================================================
            // OPTIONS = RESET FIELD FORWARD
            // =================================================

            boolean optionsPressed =
                    gamepad1.options;

            if (optionsPressed && !lastOptions) {

                headingOffset = rawHeading;
            }

            lastOptions = optionsPressed;

            double heading =
                    rawHeading - headingOffset;

            // =================================================
            // LIMELIGHT VISION UPDATE
            // =================================================

            updateVision();

            // =================================================
            // FIELD-CENTRIC DRIVE (with L1 auto-align)
            // =================================================

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            boolean l1Pressed = gamepad1.left_bumper;

            lastL1 = l1Pressed;

            // HOLD L1 = auto-align is on. Release L1 = manual control.

            autoAlignActive = l1Pressed;

            alignStatus = l1Pressed
                    ? "TURNING"
                    : "idle";

            /*
             * While L1 is HELD and tags are visible, the robot's
             * rotation is controlled automatically. You still drive
             * and strafe with the left stick. If no tags are seen,
             * you keep manual control of rotation.
             */
            if (autoAlignActive && tagsVisible) {

                double error = avgTx;

                if (Math.abs(error) <= ALIGN_DEADBAND_DEG) {

                    rx = 0.0;

                    autoAlignActive = false;

                    alignStatus = "ALIGNED";

                } else {

                    rx = clamp(
                            TURN_KP * error,
                            -TURN_MAX_POWER,
                            TURN_MAX_POWER
                    );

                    if (Math.abs(rx) < TURN_MIN_POWER) {
                        rx = Math.signum(rx) * TURN_MIN_POWER;
                    }
                }
            }

            double rotX =
                    x * Math.cos(-heading)
                            - y * Math.sin(-heading);

            double rotY =
                    x * Math.sin(-heading)
                            + y * Math.cos(-heading);

            double denominator =
                    Math.max(
                            Math.abs(rotY)
                                    + Math.abs(rotX)
                                    + Math.abs(rx),
                            1.0
                    );

            frontLeft.setPower(
                    (rotY + rotX + rx)
                            / denominator
            );

            backLeft.setPower(
                    (rotY - rotX + rx)
                            / denominator
            );

            frontRight.setPower(
                    (rotY - rotX - rx)
                            / denominator
            );

            backRight.setPower(
                    (rotY + rotX - rx)
                            / denominator
            );

            // =================================================
            // GAMEPAD INPUTS
            // =================================================

            boolean l2Pressed =
                    gamepad1.left_trigger > 0.20;

            boolean r2Pressed =
                    gamepad1.right_trigger > 0.20;

            boolean r1Pressed =
                    gamepad1.right_bumper;

            boolean newR1Press =
                    r1Pressed && !lastR1;

            // =================================================
            // R1 START REJECT SEQUENCE
            // =================================================

            if (newR1Press && !rejectSequenceActive) {

                rejectSequenceActive = true;

                rejectTimer.reset();

                gatesLatchedOpen = false;
                targetReachedOnce = false;
            }

            // =================================================
            // R1 END REJECT SEQUENCE
            // =================================================

            if (rejectSequenceActive
                    && rejectTimer.milliseconds()
                    >= TOTAL_REJECT_SEQUENCE_MS) {

                rejectSequenceActive = false;
            }

            // =================================================
            // SHOOTER SPEED ADJUSTMENT
            // =================================================

            boolean squarePressed =
                    gamepad1.square;

            boolean circlePressed =
                    gamepad1.circle;

            boolean newSquarePress =
                    squarePressed && !lastSquare;

            boolean newCirclePress =
                    circlePressed && !lastCircle;

            // Square = decrease by 50 RPM

            if (newSquarePress) {

                shooterTargetRPM -= SHOOTER_RPM_STEP;

                shooterTargetRPM =
                        clipRPM(shooterTargetRPM);
            }

            // Circle = increase by 50 RPM

            if (newCirclePress) {

                shooterTargetRPM += SHOOTER_RPM_STEP;

                shooterTargetRPM =
                        clipRPM(shooterTargetRPM);
            }

            lastSquare = squarePressed;
            lastCircle = circlePressed;

            // =================================================
            // AUTO SHOOTER RPM FROM LIMELIGHT DISTANCE
            //
            // While tags are visible, the target RPM follows the
            // distance table. It is frozen while R2 (shooting) or
            // the R1 reject sequence is running, so the speed does
            // not change in the middle of a shot. With no tags in
            // view, Square / Circle still adjust the RPM by hand.
            // =================================================

            double distanceForRpm = distancePoseIn;

            if (AUTO_RPM_ENABLED
                    && tagsVisible
                    && distanceForRpm > 0.0
                    && !r2Pressed
                    && !rejectSequenceActive) {

                shooterTargetRPM = clipRPM(
                        rpmFromDistance(distanceForRpm)
                );
            }

            // =================================================
            // ACTUAL SHOOTER RPM
            // =================================================

            double shooterTicksPerSecond =
                    Math.abs(shooter.getVelocity());

            double actualShooterRPM =
                    ticksPerSecondToRPM(
                            shooterTicksPerSecond
                    );

            // =================================================
            // CHECK IF TARGET RPM IS REACHED
            // =================================================

            boolean targetReachedNow =
                    r2Pressed
                            && actualShooterRPM
                            >= (shooterTargetRPM - SHOOTER_READY_TOLERANCE_RPM);

            // =================================================
            // START 0.5 SECOND GATE DELAY
            // =================================================

            if (!rejectSequenceActive
                    && r2Pressed
                    && targetReachedNow
                    && !targetReachedOnce) {

                targetReachedOnce = true;

                gateDelayTimer.reset();
            }

            // =================================================
            // OPEN GATES AFTER 0.5 SECONDS
            // =================================================

            if (!rejectSequenceActive
                    && r2Pressed
                    && targetReachedOnce
                    && !gatesLatchedOpen
                    && gateDelayTimer.milliseconds()
                    >= GATE_OPEN_DELAY_MS) {

                gatesLatchedOpen = true;

                nectarDelayTimer.reset();
            }

            // =================================================
            // RELEASE R2
            // =================================================

            if (!r2Pressed) {

                gatesLatchedOpen = false;
                targetReachedOnce = false;
            }

            // =================================================
            // OUTPUT PRIORITY
            //
            // 1. R1 Reject
            // 2. R2 Shoot
            // 3. L2 Feeder
            // 4. Idle
            // =================================================

            if (rejectSequenceActive) {

                // =============================================
                // R1 REJECT
                // =============================================

                shooter.setPower(0.0);

                openBothGates();

                rgb.setPosition(LIGHT_OFF_POSITION);

                double elapsed =
                        rejectTimer.milliseconds();

                // First 0.5 sec: reverse

                if (elapsed < REJECT_TIME_MS) {

                    feeder.setPower(-FEEDER_POWER);

                } else {

                    // Next 1.5 sec: forward

                    feeder.setPower(FEEDER_POWER);
                }

            } else if (r2Pressed) {

                // =============================================
                // R2 SHOOTING
                // =============================================

                feeder.setPower(FEEDER_POWER);

                shooter.setVelocity(
                        rpmToTicksPerSecond(
                                shooterTargetRPM
                        )
                );

                /*
                 * Gates remain closed until:
                 *
                 * 1. Target RPM is reached.
                 * 2. 0.5 second delay is complete.
                 *
                 * Then the POLLEN gate opens first. The NECTAR
                 * gate opens 2 seconds after the pollen gate.
                 * Both stay open until R2 is released.
                 */

                if (gatesLatchedOpen) {

                    // Pollen gate opens first

                    Psrvo.setPosition(POLLEN_GATE_OPEN);

                    // Nectar gate opens 2 seconds later

                    if (nectarDelayTimer.milliseconds()
                            >= NECTAR_OPEN_DELAY_MS) {

                        Nsrvo.setPosition(NECTAR_GATE_OPEN);

                    } else {

                        Nsrvo.setPosition(NECTAR_GATE_CLOSED);
                    }

                    rgb.setPosition(
                            LIGHT_READY_POSITION
                    );

                } else {

                    closeBothGates();

                    rgb.setPosition(
                            LIGHT_OFF_POSITION
                    );
                }

            } else if (l2Pressed) {

                // =============================================
                // L2 FEEDER ONLY
                // =============================================

                feeder.setPower(FEEDER_POWER);

                shooter.setPower(0.0);

                closeBothGates();

                rgb.setPosition(
                        LIGHT_OFF_POSITION
                );

            } else {

                // =============================================
                // IDLE
                // =============================================

                feeder.setPower(0.0);

                shooter.setPower(0.0);

                closeBothGates();

                rgb.setPosition(
                        LIGHT_OFF_POSITION
                );
            }

            // =================================================
            // BUTTON MEMORY
            // =================================================

            lastR1 = r1Pressed;

            // =================================================
            // TELEMETRY
            // =================================================

            telemetry.addLine("=== BlueV1Scrim02 ===");

            telemetry.addLine("");

            // =================================================
            // APRILTAG / LIMELIGHT TELEMETRY
            // =================================================

            telemetry.addLine("=== APRILTAGS ===");

            telemetry.addData(
                    "Auto-align (hold L1)",
                    (autoAlignActive && !tagsVisible)
                            ? "SEARCHING..."
                            : alignStatus
            );

            telemetry.addData(
                    "Tags visible",
                    tagsVisible ? tagCount : "none"
            );

            if (tagsVisible) {

                telemetry.addData(
                        "Angle to tags (tx)",
                        "%.1f deg",
                        avgTx
                );

                telemetry.addData(
                        "Distance (trig)",
                        "%.1f in",
                        distanceTrigIn
                );

                telemetry.addData(
                        "3D avg (used for RPM)",
                        "%.1f in",
                        distancePoseIn
                );

                telemetry.addData(
                        "3D median",
                        "%.1f in",
                        distancePoseMedianIn
                );

                telemetry.addData(
                        "3D closest tag",
                        "ID %d - %.1f in",
                        closestTagId,
                        distancePoseClosestIn
                );
            }

            telemetry.addLine("");

            // =================================================
            // SHOOTER TELEMETRY
            // =================================================

            telemetry.addLine("=== SHOOTER ===");

            telemetry.addData(
                    "Auto RPM (from distance)",
                    !AUTO_RPM_ENABLED
                            ? "OFF - manual"
                            : (tagsVisible ? "ON" : "no tags - manual")
            );

            telemetry.addData(
                    "Target",
                    "%.0f RPM",
                    shooterTargetRPM
            );

            telemetry.addData(
                    "Actual",
                    "%.0f RPM",
                    actualShooterRPM
            );

            telemetry.addData(
                    "Difference",
                    "%.0f RPM",
                    shooterTargetRPM - actualShooterRPM
            );

            telemetry.addData(
                    "Shooter PIDF",
                    "P %.2f  I %.2f  D %.2f  F %.2f",
                    SHOOTER_P,
                    SHOOTER_I,
                    SHOOTER_D,
                    SHOOTER_F
            );

            telemetry.addData(
                    "Reached Target Once",
                    targetReachedOnce
            );

            if (targetReachedOnce
                    && !gatesLatchedOpen
                    && r2Pressed) {

                telemetry.addData(
                        "Gate Delay",
                        "%.0f / %.0f ms",
                        gateDelayTimer.milliseconds(),
                        GATE_OPEN_DELAY_MS
                );
            }

            telemetry.addLine("");

            telemetry.addLine("Square = -50 RPM");
            telemetry.addLine("Circle = +50 RPM");

            // =================================================
            // FENCE TELEMETRY
            // =================================================

            telemetry.addLine("");
            telemetry.addLine("=== FEEDER FENCE ===");

            telemetry.addData(
                    "Fence Position",
                    "%.2f",
                    FENCE_UP_POSITION
            );

            telemetry.addData(
                    "Fence PWM",
                    fenceMoveActive ? "ON" : "OFF"
            );

            if (fenceMoveActive) {

                telemetry.addData(
                        "Fence Timer",
                        "%.0f / %.0f ms",
                        fenceTimer.milliseconds(),
                        FENCE_POWER_TIME_MS
                );
            }

            telemetry.addLine("D-pad UP = Raise Again");

            // =================================================
            // GATES TELEMETRY
            // =================================================

            telemetry.addLine("");
            telemetry.addLine("=== GATES ===");

            telemetry.addData(
                    "Gates Latched",
                    gatesLatchedOpen
            );

            if (gatesLatchedOpen && r2Pressed) {

                telemetry.addData(
                        "Nectar delay",
                        "%.0f / %.0f ms",
                        Math.min(
                                nectarDelayTimer.milliseconds(),
                                NECTAR_OPEN_DELAY_MS
                        ),
                        NECTAR_OPEN_DELAY_MS
                );
            }

            telemetry.addData(
                    "Pollen",
                    "%.2f",
                    Psrvo.getPosition()
            );

            telemetry.addData(
                    "Nectar",
                    "%.2f",
                    Nsrvo.getPosition()
            );

            // =================================================
            // REJECT TELEMETRY
            // =================================================

            telemetry.addLine("");
            telemetry.addLine("=== REJECT ===");

            telemetry.addData(
                    "Active",
                    rejectSequenceActive
            );

            if (rejectSequenceActive) {

                double elapsed =
                        rejectTimer.milliseconds();

                telemetry.addData(
                        "Phase",
                        elapsed < REJECT_TIME_MS
                                ? "REVERSE"
                                : "FEED FORWARD"
                );
            }

            // =================================================
            // CONTROL TELEMETRY
            // =================================================

            telemetry.addLine("");

            telemetry.addData("L2", l2Pressed);
            telemetry.addData("R2", r2Pressed);
            telemetry.addData("R1", r1Pressed);

            telemetry.addData(
                    "Feeder",
                    "%.2f",
                    feeder.getPower()
            );

            // =================================================
            // ROBOT POSITION TELEMETRY
            // =================================================

            telemetry.addLine("");

            telemetry.addData(
                    "X",
                    "%.1f in",
                    pose.getX(DistanceUnit.INCH)
            );

            telemetry.addData(
                    "Y",
                    "%.1f in",
                    pose.getY(DistanceUnit.INCH)
            );

            telemetry.addData(
                    "Heading",
                    "%.1f deg",
                    pose.getHeading(AngleUnit.DEGREES)
            );

            telemetry.update();
        }

        // =====================================================
        // SAFE STOP
        // =====================================================

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);

        feeder.setPower(0.0);
        shooter.setPower(0.0);

        closeBothGates();

        rgb.setPosition(LIGHT_OFF_POSITION);

        fence.setPwmDisable();

        limelight.stop();
    }

    // =========================================================
    // LIMELIGHT VISION
    // Reads every matching AprilTag it sees and averages them
    // (more tags on the target = steadier aim point).
    // =========================================================

    private void updateVision() {

        tagsVisible = false;
        tagCount = 0;

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            return;
        }

        double sumTx = 0.0;
        double sumTrig = 0.0;
        double sumPose = 0.0;
        int count = 0;
        int poseCount = 0;

        List<Double> poseDistances = new ArrayList<>();

        double closestPoseDist = Double.MAX_VALUE;
        int closestId = -1;

        for (LLResultTypes.FiducialResult tag : tags) {

            if (!isTargetId(tag.getFiducialId())) {
                continue;
            }

            double tx = tag.getTargetXDegrees();
            double ty = tag.getTargetYDegrees();

            sumTx += tx;

            // Distance method 1: trig from the vertical angle
            double angleRad =
                    Math.toRadians(CAMERA_ANGLE_DEG + ty);

            double heightDiff =
                    TAG_HEIGHT_IN - CAMERA_HEIGHT_IN;

            sumTrig += heightDiff / Math.tan(angleRad);

            // Distance method 2: straight-line distance from 3D pose
            if (tag.getTargetPoseCameraSpace() != null) {

                Position p = tag.getTargetPoseCameraSpace()
                        .getPosition()
                        .toUnit(DistanceUnit.INCH);

                double poseDist = Math.sqrt(
                        p.x * p.x + p.y * p.y + p.z * p.z);

                sumPose += poseDist;

                poseDistances.add(poseDist);

                if (poseDist < closestPoseDist) {

                    closestPoseDist = poseDist;

                    closestId = tag.getFiducialId();
                }

                poseCount++;
            }

            count++;
        }

        if (count == 0) {
            return;
        }

        tagsVisible = true;
        tagCount = count;
        avgTx = sumTx / count;
        distanceTrigIn = sumTrig / count;
        distancePoseIn = (poseCount > 0)
                ? sumPose / poseCount
                : 0.0;

        // Median and closest-tag versions of the 3D distance (display only)

        distancePoseMedianIn = 0.0;
        distancePoseClosestIn = 0.0;
        closestTagId = -1;

        if (!poseDistances.isEmpty()) {

            Collections.sort(poseDistances);

            int n = poseDistances.size();

            distancePoseClosestIn = poseDistances.get(0);

            closestTagId = closestId;

            distancePoseMedianIn = (n % 2 == 1)
                    ? poseDistances.get(n / 2)
                    : (poseDistances.get(n / 2 - 1)
                       + poseDistances.get(n / 2)) / 2.0;
        }
    }

    private boolean isTargetId(int id) {

        if (TARGET_IDS.length == 0) {
            return true;
        }

        for (int target : TARGET_IDS) {
            if (target == id) {
                return true;
            }
        }

        return false;
    }

    private static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    // =========================================================
    // FENCE UP SEQUENCE
    // =========================================================

    private void startFenceUpSequence() {

        fence.setPwmEnable();

        fence.setPosition(FENCE_UP_POSITION);

        fenceTimer.reset();

        fenceMoveActive = true;
    }

    // =========================================================
    // GATE CONTROL
    // =========================================================

    private void closeBothGates() {

        Psrvo.setPosition(POLLEN_GATE_CLOSED);

        Nsrvo.setPosition(NECTAR_GATE_CLOSED);
    }

    private void openBothGates() {

        Psrvo.setPosition(POLLEN_GATE_OPEN);

        Nsrvo.setPosition(NECTAR_GATE_OPEN);
    }

    // =========================================================
    // RPM CONVERSION
    // =========================================================

    private double rpmToTicksPerSecond(double rpm) {

        return (rpm / 60.0)
                * SHOOTER_TICKS_PER_REV;
    }

    private double ticksPerSecondToRPM(
            double ticksPerSecond) {

        return (ticksPerSecond
                / SHOOTER_TICKS_PER_REV) * 60.0;
    }

    // =========================================================
    // RPM LIMIT
    // =========================================================

    private double clipRPM(double rpm) {

        if (rpm > 6000.0) {
            return 6000.0;
        }

        if (rpm < 0.0) {
            return 0.0;
        }

        return rpm;
    }

    // =========================================================
    // DISTANCE -> RPM LOOKUP
    // =========================================================

    private double rpmFromDistance(double distanceIn) {

        double[][] table = RPM_TABLE_POSE;

        // Closer than the first point: use the first RPM
        if (distanceIn <= table[0][0]) {
            return table[0][1];
        }

        // Farther than the last point: use the last RPM
        if (distanceIn >= table[table.length - 1][0]) {
            return table[table.length - 1][1];
        }

        // In between: blend the two nearest points
        for (int i = 0; i < table.length - 1; i++) {

            double d0 = table[i][0];
            double d1 = table[i + 1][0];

            if (distanceIn >= d0 && distanceIn <= d1) {

                double t = (distanceIn - d0) / (d1 - d0);

                return table[i][1]
                        + t * (table[i + 1][1] - table[i][1]);
            }
        }

        return table[table.length - 1][1];
    }
}
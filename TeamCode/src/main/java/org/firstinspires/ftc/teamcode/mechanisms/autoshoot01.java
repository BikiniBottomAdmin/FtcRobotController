package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(
        name = "autoshoot01",
        group = "Driven By Design"
)
public class autoshoot01 extends OpMode {

    // ============================================================
    // DRIVE MOTORS
    // ============================================================

    private DcMotor frontRight;
    private DcMotor backRight;
    private DcMotor frontLeft;
    private DcMotor backLeft;

    // ============================================================
    // SHOOTER / FEEDER
    // ============================================================

    private DcMotorEx shooter;
    private DcMotor feeder;

    // ============================================================
    // POLLEN / NECTAR GATES
    // ============================================================

    private Servo Psrvo;
    private Servo Nsrvo;

    private static final double POLLEN_GATE_CLOSED = 0.00;
    private static final double POLLEN_GATE_OPEN = 0.30;

    private static final double NECTAR_GATE_CLOSED = 1.00;
    private static final double NECTAR_GATE_OPEN = 0.70;

    // ============================================================
    // FENCE
    // ============================================================

    private ServoImplEx fence;

    /*
     * Fence starts at 1.00.
     * After forward movement, it moves to 0.25
     * and stays there for the rest of autonomous.
     */
    private static final double FENCE_INIT_POSITION = 1.00;
    private static final double FENCE_UP_POSITION = 0.25;

    private boolean fenceRaised = false;

    // ============================================================
    // SENSOR / LIGHT
    // ============================================================

    private DistanceSensor pdistance;

    private Servo rgb;

    private static final double LIGHT_OFF_POSITION = 0.20;
    private static final double LIGHT_READY_POSITION = 0.40;

    // ============================================================
    // PINPOINT
    // ============================================================

    private GoBildaPinpointDriver pinpoint;

    private static final double PINPOINT_X_OFFSET_MM = -70.0;
    private static final double PINPOINT_Y_OFFSET_MM = -170.0;

    // ============================================================
    // SHOOTER SETTINGS
    // ============================================================

    private static final double SHOOTER_TICKS_PER_REV = 28.0;

    private static final double SHOOTER_TARGET_RPM = 3180.0;

    private static final double FEEDER_POWER = 1.00;

    /*
     * Once shooter reaches target RPM,
     * wait 0.5 sec before opening gates.
     */
    private static final double GATE_OPEN_DELAY_MS = 500.0;

    private boolean targetReachedOnce = false;
    private boolean gatesLatchedOpen = false;

    private final ElapsedTime gateDelayTimer =
            new ElapsedTime();

    // ============================================================
    // POLLEN COUNT
    // ============================================================

    private static final double POLLEN_TRIGGER_MM = 40.0;

    private double pollenReferenceDistanceMm = 0.0;

    private int pollenCount = 0;

    private boolean lastPollenDetected = false;

    // ============================================================
    // DISTANCES
    // ============================================================

    private static final double INCH_TO_MM = 25.4;

    private static final double MOVE_6_IN =
            6.0 * INCH_TO_MM;

    private static final double MOVE_3_IN =
            3.0 * INCH_TO_MM;

    private static final double MOVE_36_IN =
            36.0 * INCH_TO_MM;

    private static final double MOVE_90_IN =
            90.0 * INCH_TO_MM;

    // ============================================================
    // DRIVE CONTROL
    // ============================================================

    private static final double POSITION_TOLERANCE_MM = 15.0;

    private static final double HEADING_TOLERANCE_DEG = 2.0;

    private static final double DRIVE_KP = 0.0012;

    private static final double HEADING_KP = 0.015;

    private static final double MIN_DRIVE_POWER = 0.10;

    private static final double SHORT_MOVE_MAX_POWER = 0.25;

    private static final double LONG_MOVE_MAX_POWER = 0.40;

    private static final double MAX_TURN_POWER = 0.30;

    private static final double MIN_TURN_POWER = 0.10;

    /*
     * CONFIRMED PHYSICAL TEST:
     *
     * -1.0 gives correct forward/backward movement.
     */
    private static final double DRIVE_SIGN = -1.0;

    // ============================================================
    // AUTONOMOUS STATE
    // ============================================================

    private int action = 0;

    private boolean actionStarted = false;

    private final ElapsedTime actionTimer =
            new ElapsedTime();

    // ============================================================
    // MOVE STATE
    // ============================================================

    private double moveStartX = 0.0;
    private double moveStartY = 0.0;
    private double moveStartHeading = 0.0;

    // ============================================================
    // TURN STATE
    // ============================================================

    private double turnTargetHeading = 0.0;

    // ============================================================
    // INIT
    // ============================================================

    @Override
    public void init() {

        // --------------------------------------------------------
        // DRIVE
        // --------------------------------------------------------

        frontRight =
                hardwareMap.get(
                        DcMotor.class,
                        "FRmtr"
                );

        backRight =
                hardwareMap.get(
                        DcMotor.class,
                        "BRmtr"
                );

        frontLeft =
                hardwareMap.get(
                        DcMotor.class,
                        "FLmtr"
                );

        backLeft =
                hardwareMap.get(
                        DcMotor.class,
                        "BLmtr"
                );

        // --------------------------------------------------------
        // SHOOTER / FEEDER
        // --------------------------------------------------------

        shooter =
                hardwareMap.get(
                        DcMotorEx.class,
                        "SHOOTmtr"
                );

        feeder =
                hardwareMap.get(
                        DcMotor.class,
                        "FEEDmtr"
                );

        // --------------------------------------------------------
        // POLLEN / NECTAR GATES
        // --------------------------------------------------------

        Psrvo =
                hardwareMap.get(
                        Servo.class,
                        "Psrvo"
                );

        Nsrvo =
                hardwareMap.get(
                        Servo.class,
                        "Nsrvo"
                );

        // --------------------------------------------------------
        // RGB
        // --------------------------------------------------------

        rgb =
                hardwareMap.get(
                        Servo.class,
                        "rgb"
                );

        // --------------------------------------------------------
        // FENCE
        // --------------------------------------------------------

        fence =
                (ServoImplEx) hardwareMap.get(
                        Servo.class,
                        "fence"
                );

        // --------------------------------------------------------
        // POLLEN SENSOR
        // --------------------------------------------------------

        pdistance =
                hardwareMap.get(
                        DistanceSensor.class,
                        "pdistance"
                );

        // --------------------------------------------------------
        // PINPOINT
        // --------------------------------------------------------

        pinpoint =
                hardwareMap.get(
                        GoBildaPinpointDriver.class,
                        "ppoc"
                );

        // ========================================================
        // PINPOINT SETUP
        // ========================================================

        pinpoint.setOffsets(
                PINPOINT_X_OFFSET_MM,
                PINPOINT_Y_OFFSET_MM,
                DistanceUnit.MM
        );

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver
                        .GoBildaOdometryPods
                        .goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver
                        .EncoderDirection
                        .FORWARD,

                GoBildaPinpointDriver
                        .EncoderDirection
                        .FORWARD
        );

        pinpoint.resetPosAndIMU();

        // ========================================================
        // MOTOR DIRECTIONS
        // ========================================================

        frontLeft.setDirection(
                DcMotor.Direction.REVERSE
        );

        backLeft.setDirection(
                DcMotor.Direction.REVERSE
        );

        frontRight.setDirection(
                DcMotor.Direction.FORWARD
        );

        backRight.setDirection(
                DcMotor.Direction.FORWARD
        );

        shooter.setDirection(
                DcMotor.Direction.REVERSE
        );

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        // ========================================================
        // BRAKE MODE
        // ========================================================

        frontLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        frontRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        backLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        backRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        feeder.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        // ========================================================
        // SAFE START
        // ========================================================

        stopDrive();

        stopShooterSystem();

        closeBothGates();

        rgb.setPosition(
                LIGHT_OFF_POSITION
        );

        // ========================================================
        // FENCE INITIAL POSITION
        // ========================================================

        /*
         * Keep fence at 1.00 while initialized.
         */
        fence.setPwmEnable();

        fence.setPosition(
                FENCE_INIT_POSITION
        );

        fenceRaised = false;

        // ========================================================
        // READY SCREEN
        // ========================================================

        telemetry.addLine(
                "AUTOSHOOT01 READY"
        );

        telemetry.addLine("");

        telemetry.addLine(
                "Fence INIT = 1.00"
        );

        telemetry.addLine("");

        telemetry.addLine(
                "1. Forward 6 in"
        );

        telemetry.addLine(
                "2. Fence to 0.25 and HOLD"
        );

        telemetry.addLine(
                "3. Backward 3 in"
        );

        telemetry.addLine(
                "4. Shoot 4 Pollen"
        );

        telemetry.addLine(
                "5. Shooter OFF"
        );

        telemetry.addLine(
                "6. Turn CCW 90"
        );

        telemetry.addLine(
                "7. Forward 36 in"
        );

        telemetry.addLine(
                "8. Turn CW 90"
        );

        telemetry.addLine(
                "9. Forward 90 in"
        );

        telemetry.update();
    }

    // ============================================================
    // START
    // ============================================================

    @Override
    public void start() {

        stopDrive();

        stopShooterSystem();

        pinpoint.resetPosAndIMU();

        pollenReferenceDistanceMm =
                pdistance.getDistance(
                        DistanceUnit.MM
                );

        action = 0;

        actionStarted = false;

        targetReachedOnce = false;

        gatesLatchedOpen = false;

        pollenCount = 0;

        lastPollenDetected = false;

        fenceRaised = false;

        /*
         * At autonomous START, keep fence at 1.00
         * until the forward movement is completed.
         */
        fence.setPwmEnable();

        fence.setPosition(
                FENCE_INIT_POSITION
        );

        actionTimer.reset();
    }

    // ============================================================
    // LOOP
    // ============================================================

    @Override
    public void loop() {

        pinpoint.update();

        // ========================================================
        // KEEP FENCE IN REQUIRED POSITION
        // ========================================================

        fence.setPwmEnable();

        if (fenceRaised) {

            fence.setPosition(
                    FENCE_UP_POSITION
            );

        } else {

            fence.setPosition(
                    FENCE_INIT_POSITION
            );
        }

        // ========================================================
        // AUTONOMOUS SEQUENCE
        // ========================================================

        switch (action) {

            // ====================================================
            // 1 — FORWARD 6"
            // ====================================================

            case 0:

                if (relativeMove(
                        MOVE_6_IN,
                        0.0,
                        SHORT_MOVE_MAX_POWER
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // 2 — RAISE FENCE TO 0.25 AND HOLD
            // ====================================================

            case 1:

                fenceRaised = true;

                fence.setPwmEnable();

                fence.setPosition(
                        FENCE_UP_POSITION
                );

                nextAction();

                break;

            // ====================================================
            // 3 — BACKWARD 3"
            // ====================================================

            case 2:

                if (relativeMove(
                        -MOVE_3_IN,
                        0.0,
                        SHORT_MOVE_MAX_POWER
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // 4 — SHOOT 4 POLLEN
            // ====================================================

            case 3:

                if (shootPollen(
                        4,
                        6.0
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // 5 — SHOOTER OFF
            // ====================================================

            case 4:

                stopShooterSystem();

                nextAction();

                break;

            // ====================================================
            // 6 — TURN CCW 90°
            // ====================================================

            case 5:

                if (rotateRelative(
                        90.0
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // 7 — FORWARD 36"
            // ====================================================

            case 6:

                if (relativeMove(
                        MOVE_36_IN,
                        0.0,
                        LONG_MOVE_MAX_POWER
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // 8 — TURN CW 90°
            // ====================================================

            case 7:

                if (rotateRelative(
                        -90.0
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // 9 — FORWARD 90"
            // ====================================================

            case 8:

                if (relativeMove(
                        MOVE_90_IN,
                        0.0,
                        LONG_MOVE_MAX_POWER
                )) {

                    nextAction();
                }

                break;

            // ====================================================
            // COMPLETE
            // ====================================================

            default:

                stopDrive();

                stopShooterSystem();

                /*
                 * Continue holding fence at 0.25.
                 */
                fenceRaised = true;

                fence.setPwmEnable();

                fence.setPosition(
                        FENCE_UP_POSITION
                );

                rgb.setPosition(
                        LIGHT_READY_POSITION
                );

                telemetry.addLine(
                        "AUTOSHOOT01 COMPLETE"
                );

                break;
        }

        // ========================================================
        // TELEMETRY
        // ========================================================

        Pose2D pose =
                pinpoint.getPosition();

        double actualShooterRPM =
                ticksPerSecondToRPM(
                        Math.abs(
                                shooter.getVelocity()
                        )
                );

        telemetry.addData(
                "Action",
                action
        );

        telemetry.addData(
                "X",
                "%.1f in",
                pose.getX(
                        DistanceUnit.INCH
                )
        );

        telemetry.addData(
                "Y",
                "%.1f in",
                pose.getY(
                        DistanceUnit.INCH
                )
        );

        telemetry.addData(
                "Heading",
                "%.1f deg",
                pose.getHeading(
                        AngleUnit.DEGREES
                )
        );

        telemetry.addData(
                "Shooter",
                "%.0f / %.0f RPM",
                actualShooterRPM,
                SHOOTER_TARGET_RPM
        );

        telemetry.addData(
                "Pollen",
                pollenCount
        );

        telemetry.addData(
                "Gates",
                gatesLatchedOpen
                        ? "OPEN"
                        : "CLOSED"
        );

        telemetry.addData(
                "Fence Command",
                fenceRaised
                        ? "0.25 UP"
                        : "1.00 INIT"
        );

        telemetry.addData(
                "Fence Position",
                "%.2f",
                fence.getPosition()
        );

        telemetry.update();
    }

    // ============================================================
    // SHOOT POLLEN
    // ============================================================

    private boolean shootPollen(
            int targetCount,
            double timeoutSeconds) {

        if (!actionStarted) {

            actionStarted = true;

            actionTimer.reset();

            pollenCount = 0;

            lastPollenDetected =
                    isPollenDetected();

            targetReachedOnce = false;

            gatesLatchedOpen = false;

            closeBothGates();
        }

        feeder.setPower(
                FEEDER_POWER
        );

        shooter.setVelocity(
                rpmToTicksPerSecond(
                        SHOOTER_TARGET_RPM
                )
        );

        double actualRPM =
                ticksPerSecondToRPM(
                        Math.abs(
                                shooter.getVelocity()
                        )
                );

        boolean targetReachedNow =
                actualRPM
                        >= SHOOTER_TARGET_RPM;

        // --------------------------------------------------------
        // START GATE DELAY
        // --------------------------------------------------------

        if (
                targetReachedNow
                        &&
                        !targetReachedOnce
        ) {

            targetReachedOnce = true;

            gateDelayTimer.reset();
        }

        // --------------------------------------------------------
        // OPEN GATES AFTER 0.5 SEC
        // --------------------------------------------------------

        if (
                targetReachedOnce
                        &&
                        !gatesLatchedOpen
                        &&
                        gateDelayTimer.milliseconds()
                                >= GATE_OPEN_DELAY_MS
        ) {

            gatesLatchedOpen = true;
        }

        if (gatesLatchedOpen) {

            openBothGates();

            rgb.setPosition(
                    LIGHT_READY_POSITION
            );

        } else {

            closeBothGates();

            rgb.setPosition(
                    LIGHT_OFF_POSITION
            );
        }

        // --------------------------------------------------------
        // COUNT POLLEN
        // --------------------------------------------------------

        boolean pollenDetected =
                isPollenDetected();

        if (
                pollenDetected
                        &&
                        !lastPollenDetected
        ) {

            pollenCount++;
        }

        lastPollenDetected =
                pollenDetected;

        // --------------------------------------------------------
        // TARGET REACHED
        // --------------------------------------------------------

        if (pollenCount
                >= targetCount) {

            stopShooterSystem();

            return true;
        }

        // --------------------------------------------------------
        // SAFETY TIMEOUT
        // --------------------------------------------------------

        if (actionTimer.seconds()
                >= timeoutSeconds) {

            stopShooterSystem();

            return true;
        }

        return false;
    }

    // ============================================================
    // POLLEN SENSOR
    // ============================================================

    private boolean isPollenDetected() {

        double current =
                pdistance.getDistance(
                        DistanceUnit.MM
                );

        if (
                Double.isNaN(current)
                        ||
                        Double.isInfinite(current)
        ) {

            return false;
        }

        return
                pollenReferenceDistanceMm
                        - current
                        >= POLLEN_TRIGGER_MM;
    }

    // ============================================================
    // RELATIVE MOVE
    // ============================================================

    private boolean relativeMove(
            double forwardTargetMm,
            double leftTargetMm,
            double maxPower) {

        pinpoint.update();

        Pose2D pose =
                pinpoint.getPosition();

        if (!actionStarted) {

            moveStartX =
                    pose.getX(
                            DistanceUnit.MM
                    );

            moveStartY =
                    pose.getY(
                            DistanceUnit.MM
                    );

            moveStartHeading =
                    pose.getHeading(
                            AngleUnit.DEGREES
                    );

            actionStarted = true;

            actionTimer.reset();
        }

        double dx =
                pose.getX(
                        DistanceUnit.MM
                )
                        - moveStartX;

        double dy =
                pose.getY(
                        DistanceUnit.MM
                )
                        - moveStartY;

        double h =
                Math.toRadians(
                        moveStartHeading
                );

        double traveledForward =
                Math.cos(h) * dx
                        +
                        Math.sin(h) * dy;

        double traveledLeft =
                -Math.sin(h) * dx
                        +
                        Math.cos(h) * dy;

        double forwardError =
                forwardTargetMm
                        - traveledForward;

        double leftError =
                leftTargetMm
                        - traveledLeft;

        double totalError =
                Math.hypot(
                        forwardError,
                        leftError
                );

        if (totalError
                <= POSITION_TOLERANCE_MM) {

            stopDrive();

            return true;
        }

        double forward =
                Range.clip(
                        forwardError
                                * DRIVE_KP,
                        -maxPower,
                        maxPower
                );

        double left =
                Range.clip(
                        leftError
                                * DRIVE_KP,
                        -maxPower,
                        maxPower
                );

        if (
                Math.abs(forwardError)
                        > POSITION_TOLERANCE_MM
                        &&
                        Math.abs(forward)
                                < MIN_DRIVE_POWER
        ) {

            forward =
                    Math.copySign(
                            MIN_DRIVE_POWER,
                            forward
                    );
        }

        if (
                Math.abs(leftError)
                        > POSITION_TOLERANCE_MM
                        &&
                        Math.abs(left)
                                < MIN_DRIVE_POWER
        ) {

            left =
                    Math.copySign(
                            MIN_DRIVE_POWER,
                            left
                    );
        }

        double currentHeading =
                pose.getHeading(
                        AngleUnit.DEGREES
                );

        double headingError =
                normalizeDegrees(
                        moveStartHeading
                                - currentHeading
                );

        double turn =
                Range.clip(
                        -headingError
                                * HEADING_KP,
                        -MAX_TURN_POWER,
                        MAX_TURN_POWER
                );

        setMecanumPower(
                forward,
                left,
                turn
        );

        return false;
    }

    // ============================================================
    // ROTATION
    //
    // + = COUNTERCLOCKWISE
    // - = CLOCKWISE
    // ============================================================

    private boolean rotateRelative(
            double relativeDegrees) {

        pinpoint.update();

        Pose2D pose =
                pinpoint.getPosition();

        if (!actionStarted) {

            double startingHeading =
                    pose.getHeading(
                            AngleUnit.DEGREES
                    );

            turnTargetHeading =
                    normalizeDegrees(
                            startingHeading
                                    + relativeDegrees
                    );

            actionStarted = true;

            actionTimer.reset();
        }

        double currentHeading =
                pose.getHeading(
                        AngleUnit.DEGREES
                );

        double headingError =
                normalizeDegrees(
                        turnTargetHeading
                                - currentHeading
                );

        if (Math.abs(headingError)
                <= HEADING_TOLERANCE_DEG) {

            stopDrive();

            return true;
        }

        double turn =
                Range.clip(
                        -headingError
                                * HEADING_KP,
                        -MAX_TURN_POWER,
                        MAX_TURN_POWER
                );

        if (Math.abs(turn)
                < MIN_TURN_POWER) {

            turn =
                    Math.copySign(
                            MIN_TURN_POWER,
                            turn
                    );
        }

        setMecanumPower(
                0.0,
                0.0,
                turn
        );

        return false;
    }

    // ============================================================
    // POLLEN / NECTAR GATES
    // ============================================================

    private void closeBothGates() {

        Psrvo.setPosition(
                POLLEN_GATE_CLOSED
        );

        Nsrvo.setPosition(
                NECTAR_GATE_CLOSED
        );
    }

    private void openBothGates() {

        Psrvo.setPosition(
                POLLEN_GATE_OPEN
        );

        Nsrvo.setPosition(
                NECTAR_GATE_OPEN
        );
    }

    // ============================================================
    // RPM
    // ============================================================

    private double rpmToTicksPerSecond(
            double rpm) {

        return
                (rpm / 60.0)
                        * SHOOTER_TICKS_PER_REV;
    }

    private double ticksPerSecondToRPM(
            double ticksPerSecond) {

        return
                (ticksPerSecond
                        / SHOOTER_TICKS_PER_REV)
                        * 60.0;
    }

    // ============================================================
    // STOP SHOOTER
    // ============================================================

    private void stopShooterSystem() {

        feeder.setPower(0.0);

        shooter.setPower(0.0);

        closeBothGates();

        rgb.setPosition(
                LIGHT_OFF_POSITION
        );

        targetReachedOnce = false;

        gatesLatchedOpen = false;
    }

    // ============================================================
    // MECANUM
    // ============================================================

    private void setMecanumPower(
            double forward,
            double left,
            double turn) {

        // --------------------------------------------------------
        // CONFIRMED FORWARD/BACKWARD CORRECTION
        // --------------------------------------------------------

        forward *= DRIVE_SIGN;

        double fl =
                forward
                        + left
                        + turn;

        double bl =
                forward
                        - left
                        + turn;

        double fr =
                forward
                        - left
                        - turn;

        double br =
                forward
                        + left
                        - turn;

        double max =
                Math.max(
                        1.0,
                        Math.max(
                                Math.abs(fl),
                                Math.max(
                                        Math.abs(bl),
                                        Math.max(
                                                Math.abs(fr),
                                                Math.abs(br)
                                        )
                                )
                        )
                );

        frontLeft.setPower(
                fl / max
        );

        backLeft.setPower(
                bl / max
        );

        frontRight.setPower(
                fr / max
        );

        backRight.setPower(
                br / max
        );
    }

    // ============================================================
    // NEXT ACTION
    // ============================================================

    private void nextAction() {

        stopDrive();

        action++;

        actionStarted = false;

        actionTimer.reset();
    }

    // ============================================================
    // NORMALIZE HEADING
    // ============================================================

    private double normalizeDegrees(
            double angle) {

        while (angle > 180.0) {

            angle -= 360.0;
        }

        while (angle < -180.0) {

            angle += 360.0;
        }

        return angle;
    }

    // ============================================================
    // STOP DRIVE
    // ============================================================

    private void stopDrive() {

        frontLeft.setPower(0.0);

        frontRight.setPower(0.0);

        backLeft.setPower(0.0);

        backRight.setPower(0.0);
    }

    // ============================================================
    // STOP
    // ============================================================

    @Override
    public void stop() {

        stopDrive();

        stopShooterSystem();

        /*
         * Release fence only when autonomous itself ends.
         */
        fence.setPwmDisable();
    }
}
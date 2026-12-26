package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(
        name = "autodefense01",
        group = "Driven By Design"
)
public class autodefense01 extends OpMode {

    // ============================================================
    // DRIVE MOTORS
    // ============================================================

    private DcMotor frontRight;
    private DcMotor backRight;
    private DcMotor frontLeft;
    private DcMotor backLeft;

    // ============================================================
    // PINPOINT
    // ============================================================

    private GoBildaPinpointDriver pinpoint;

    private static final double PINPOINT_X_OFFSET_MM = -70.0;
    private static final double PINPOINT_Y_OFFSET_MM = -170.0;

    // ============================================================
    // FENCE
    // SAME LOGIC AS AUTOSHOOT01
    // ============================================================

    private ServoImplEx fence;

    /*
     * Fence starts at 1.00.
     *
     * After the robot finishes its forward move,
     * the fence moves to 0.25 and remains there.
     */
    private static final double FENCE_INIT_POSITION = 1.00;

    private static final double FENCE_UP_POSITION = 0.25;

    private boolean fenceRaised = false;

    // ============================================================
    // DISTANCE
    // ============================================================

    private static final double INCH_TO_MM = 25.4;

    private static final double TARGET_DISTANCE_MM = 14.0 * INCH_TO_MM;

    // ============================================================
    // DRIVE CONTROL
    // ============================================================

    private static final double POSITION_TOLERANCE_MM = 15.0;

    private static final double DRIVE_KP = 0.0012;

    private static final double HEADING_KP = 0.015;

    private static final double MAX_DRIVE_POWER = 0.30;

    private static final double MIN_DRIVE_POWER = 0.10;

    private static final double MAX_TURN_POWER = 0.15;

    /*
     * CONFIRMED PHYSICAL TEST:
     *
     * -1.0 gives the correct physical
     * forward direction.
     */
    private static final double DRIVE_SIGN = -1.0;

    // ============================================================
    // STATE MACHINE
    // ============================================================

    private int action = 0;

    private boolean actionStarted = false;

    // ============================================================
    // MOVE START POSE
    // ============================================================

    private double moveStartX = 0.0;

    private double moveStartY = 0.0;

    private double moveStartHeading = 0.0;

    // ============================================================
    // INIT
    // ============================================================

    @Override
    public void init() {

        // --------------------------------------------------------
        // DRIVE MOTORS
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
        // FENCE
        // --------------------------------------------------------

        fence =
                (ServoImplEx) hardwareMap.get(
                        Servo.class,
                        "fence"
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

        // ========================================================
        // SAFE START
        // ========================================================

        stopDrive();

        // ========================================================
        // FENCE INITIAL POSITION
        // ========================================================

        /*
         * Same fence startup logic as autoshoot01.
         *
         * Fence is held at 1.00 during initialization.
         */
        fence.setPwmEnable();

        fence.setPosition(
                FENCE_INIT_POSITION
        );

        fenceRaised = false;

        // ========================================================
        // READY TELEMETRY
        // ========================================================

        telemetry.addLine(
                "AUTODEFENSE01 READY"
        );

        telemetry.addLine("");

        telemetry.addLine(
                "Fence INIT = 1.00"
        );

        telemetry.addLine("");

        telemetry.addLine(
                "1. Forward 12 inches"
        );

        telemetry.addLine(
                "2. Fence to 0.25 and HOLD"
        );

        telemetry.addLine("");

        telemetry.addLine(
                "DRIVE_SIGN = -1.0"
        );

        telemetry.update();
    }

    // ============================================================
    // START
    // ============================================================

    @Override
    public void start() {

        pinpoint.resetPosAndIMU();

        action = 0;

        actionStarted = false;

        fenceRaised = false;

        stopDrive();

        /*
         * At autonomous START,
         * keep the fence at 1.00.
         */
        fence.setPwmEnable();

        fence.setPosition(
                FENCE_INIT_POSITION
        );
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

        /*
         * Before forward movement is finished:
         * fence stays at 1.00.
         *
         * After Action 1:
         * fence stays at 0.25.
         */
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
            // 1 — FORWARD 12"
            // ====================================================

            case 0:

                if (moveForward()) {

                    stopDrive();

                    action++;

                    actionStarted = false;
                }

                break;

            // ====================================================
            // 2 — FENCE TO 0.25 AND HOLD
            // ====================================================

            case 1:

                stopDrive();

                fenceRaised = true;

                fence.setPwmEnable();

                fence.setPosition(
                        FENCE_UP_POSITION
                );

                action++;

                break;

            // ====================================================
            // COMPLETE
            // ====================================================

            default:

                stopDrive();

                /*
                 * Keep fence at 0.25
                 * for the rest of autonomous.
                 */
                fenceRaised = true;

                fence.setPwmEnable();

                fence.setPosition(
                        FENCE_UP_POSITION
                );

                telemetry.addLine(
                        "AUTODEFENSE01 COMPLETE"
                );

                break;
        }

        // ========================================================
        // TELEMETRY
        // ========================================================

        Pose2D pose =
                pinpoint.getPosition();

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
    // MOVE FORWARD
    // ============================================================

    private boolean moveForward() {

        pinpoint.update();

        Pose2D pose =
                pinpoint.getPosition();

        // --------------------------------------------------------
        // CAPTURE START POSITION
        // --------------------------------------------------------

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
        }

        // --------------------------------------------------------
        // POSITION CHANGE
        // --------------------------------------------------------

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

        // --------------------------------------------------------
        // FIELD DELTA -> ROBOT START FRAME
        // --------------------------------------------------------

        double h =
                Math.toRadians(
                        moveStartHeading
                );

        double traveledForward =
                Math.cos(h) * dx
                        +
                        Math.sin(h) * dy;

        // --------------------------------------------------------
        // DISTANCE ERROR
        // --------------------------------------------------------

        double error =
                TARGET_DISTANCE_MM
                        - traveledForward;

        // --------------------------------------------------------
        // FINISHED
        // --------------------------------------------------------

        if (Math.abs(error)
                <= POSITION_TOLERANCE_MM) {

            stopDrive();

            return true;
        }

        // --------------------------------------------------------
        // DRIVE POWER
        // --------------------------------------------------------

        double forward =
                Range.clip(
                        error
                                * DRIVE_KP,
                        -MAX_DRIVE_POWER,
                        MAX_DRIVE_POWER
                );

        if (Math.abs(forward)
                < MIN_DRIVE_POWER) {

            forward =
                    Math.copySign(
                            MIN_DRIVE_POWER,
                            forward
                    );
        }

        // --------------------------------------------------------
        // HOLD ORIGINAL HEADING
        // --------------------------------------------------------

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

        // --------------------------------------------------------
        // DRIVE
        // --------------------------------------------------------

        setMecanumPower(
                forward,
                0.0,
                turn
        );

        // --------------------------------------------------------
        // MOVE TELEMETRY
        // --------------------------------------------------------

        telemetry.addData(
                "Target",
                "%.1f mm",
                TARGET_DISTANCE_MM
        );

        telemetry.addData(
                "Traveled",
                "%.1f mm",
                traveledForward
        );

        telemetry.addData(
                "Remaining",
                "%.1f mm",
                error
        );

        return false;
    }

    // ============================================================
    // MECANUM POWER
    // ============================================================

    private void setMecanumPower(
            double forward,
            double left,
            double turn) {

        // --------------------------------------------------------
        // CONFIRMED DRIVE DIRECTION
        // --------------------------------------------------------

        forward *= DRIVE_SIGN;

        // --------------------------------------------------------
        // MECANUM MIX
        // --------------------------------------------------------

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

        // --------------------------------------------------------
        // NORMALIZE
        // --------------------------------------------------------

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

        /*
         * Release fence power only when the
         * autonomous OpMode itself stops.
         */
        fence.setPwmDisable();
    }
}
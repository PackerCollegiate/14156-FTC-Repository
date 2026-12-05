package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * PINPOINT DRIVE AUTO
 * Drives to spots using the goBILDA Pinpoint. The main tool is:
 *
 *     driveTo(x, y, heading, timeoutSeconds);
 *
 * COORDINATES (all measured from where the robot STARTS, facing forward):
 *   x       = inches FORWARD from the start
 *   y       = inches LEFT from the start (negative = right)
 *   heading = degrees, 0 = facing the way it started, + = turned LEFT, - = turned RIGHT
 *
 * !!! UNTESTED: written before the Pinpoint was on the robot.
 * !!! TODO: set pod offsets + pod type (same as PinpointTest), and run PinpointTest FIRST.
 * !!! First run: put the robot on the floor with lots of space, and be ready to press STOP.
 */
@Autonomous(name = "Pinpoint Drive Auto", group = "Test")
public class PinpointDriveAuto extends LinearOpMode {

    // ---------- Pinpoint setup (TODO: same values as PinpointTest) ----------
    static final double X_OFFSET_MM = 0;   // TODO: from CAD
    static final double Y_OFFSET_MM = 0;   // TODO: from CAD

    // ---------- Driving settings you can change ----------
    static final double DRIVE_KP     = 0.05;  // drive power per inch away from the spot
    static final double DRIVE_MIN    = 0.10;  // smallest drive power, so it doesn't stall just short
    static final double DRIVE_MAX    = 0.50;  // fastest it will drive (keep lowish: wheels slip)

    static final double TURN_KP      = 0.02;  // turn power per degree off
    static final double TURN_MIN     = 0.06;  // smallest turn power
    static final double TURN_MAX     = 0.40;  // fastest it will turn

    static final double POS_TOLERANCE_IN      = 1.0;  // within 1 inch counts as "there"
    static final double HEADING_TOLERANCE_DEG = 2.0;  // within 2 degrees counts as "there"
    // ------------------------------------------------------

    DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode() {

        // Same motor names and directions as motor_test
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);

        // BRAKE so the robot stops right where we tell it, instead of coasting
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Pinpoint (name must match the robot configuration)
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_OFFSET_MM, Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD); // TODO: pod type
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,   // TODO: same as PinpointTest
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();   // start = 0, 0, 0. Robot must be still!

        telemetry.addLine("Keep robot still. Press START when ready.");
        telemetry.update();
        waitForStart();

        // ================= THE AUTONOMOUS PATH =================
        // Test path: a 24-inch square, then turn around. Change this to your real path later.
        driveTo(24,  0,   0, 3);    // forward 24 in
        driveTo(24, 24,   0, 3);    // strafe left 24 in
        driveTo( 0, 24,   0, 3);    // back 24 in
        driveTo( 0,  0,   0, 3);    // strafe right back to start
        driveTo( 0,  0,  90, 3);    // turn left to face 90 degrees
        driveTo( 0,  0,   0, 3);    // turn back
        // ========================================================

        stopDriving();
    }

    /*
     * Drive to (x, y) and turn to heading, all at the same time.
     * Stops when it's within tolerance, OR when timeoutSeconds runs out
     * (so a bump or a stuck wheel can never freeze the whole 30-second auton).
     */
    void driveTo(double targetX, double targetY, double targetHeadingDeg, double timeoutSeconds) {
        ElapsedTime timer = new ElapsedTime();
        int loopsInPlace = 0;

        while (opModeIsActive() && timer.seconds() < timeoutSeconds) {

            // 1. Where are we now?
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH);
            double y = pose.getY(DistanceUnit.INCH);
            double heading = pose.getHeading(AngleUnit.DEGREES);

            // 2. How far off are we? (in field directions)
            double errorX = targetX - x;
            double errorY = targetY - y;
            double distance = Math.hypot(errorX, errorY);

            // Heading error, wrapped so it always turns the SHORT way (-180 to 180)
            double headingError = AngleUnit.normalizeDegrees(targetHeadingDeg - heading);

            boolean atSpot    = distance < POS_TOLERANCE_IN;
            boolean atHeading = Math.abs(headingError) < HEADING_TOLERANCE_DEG;

            // Done when we've been in place for a few loops in a row (not just passing through)
            if (atSpot && atHeading) {
                loopsInPlace++;
                if (loopsInPlace >= 5) break;
            } else {
                loopsInPlace = 0;
            }

            // 3. Turn the field error into robot directions.
            // If the robot is turned, "field forward" isn't "robot forward" anymore.
            double h = Math.toRadians(heading);
            double robotForward =  errorX * Math.cos(h) + errorY * Math.sin(h);
            double robotLeft    = -errorX * Math.sin(h) + errorY * Math.cos(h);

            // 4. How hard to drive: farther away = faster, but between DRIVE_MIN and DRIVE_MAX
            double forwardPower = 0, rightPower = 0;
            if (!atSpot) {
                double speed = clamp(DRIVE_KP * distance, DRIVE_MIN, DRIVE_MAX);
                forwardPower =  speed * (robotForward / distance);
                rightPower   = -speed * (robotLeft / distance);   // drive() uses RIGHT, Pinpoint uses LEFT
            }

            // 5. How hard to turn (same idea as the Limelight aim)
            double turnPower = 0;
            if (!atHeading) {
                double turn = TURN_KP * headingError + Math.copySign(TURN_MIN, headingError);
                turnPower = -clamp(turn, -TURN_MAX, TURN_MAX);  // minus: drive() turns RIGHT for +, heading + is LEFT
            }

            drive(forwardPower, rightPower, turnPower);

            telemetry.addData("Target", "x %.1f  y %.1f  h %.0f", targetX, targetY, targetHeadingDeg);
            telemetry.addData("Now",    "x %.1f  y %.1f  h %.0f", x, y, heading);
            telemetry.addData("Off by", "%.1f in, %.1f deg", distance, headingError);
            telemetry.update();
        }

        stopDriving();
    }

    double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    void stopDriving() {
        drive(0, 0, 0);
    }

    // Same drive math as motor_test
    void drive(double forward, double right, double rotate) {
        double frontLeftPower  = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower  = forward + right - rotate;
        double backLeftPower   = forward - right + rotate;

        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setPower(frontLeftPower / maxPower);
        frontRightDrive.setPower(frontRightPower / maxPower);
        backLeftDrive.setPower(backLeftPower / maxPower);
        backRightDrive.setPower(backRightPower / maxPower);
    }
}
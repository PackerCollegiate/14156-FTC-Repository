package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/*
 * AIM TEST BLUE  (aiming ONLY - no launchers, gates, feed or intake)
 * Drive + Limelight auto-aim at the BLUE goal (pipeline 3).
 *
 * NOTE: there is a matching RED file. If you change a setting here, change it there too.
 *
 * GAMEPAD 1:
 *   Left stick         = drive / strafe
 *   Right stick        = turn
 *   Hold LEFT TRIGGER  = auto-aim at the goal (rumbles once when lined up)
 */
@TeleOp(name = "Aim Test BLUE", group = "Test")
public class AimTestBlue extends LinearOpMode {

    // ---------- Settings you can change ----------
    static final int GOAL_PIPELINE = 3;   // BLUE goal

    static final double MAX_SPEED = 0.65;   // same slow-down you used in motor_test

    static final double AIM_KP        = 0.02; // turn strength per degree off target
    static final double AIM_MIN_TURN  = 0.05; // smallest turn, so it doesn't stall just short
    static final double AIM_MAX_TURN  = 0.4;  // fastest it will turn while aiming
    static final double AIM_TOLERANCE = 1.0;  // degrees: closer than this counts as lined up
    // ---------------------------------------------

    DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;

    @Override
    public void runOpMode() {

        // Same motor names and directions as your motor_test
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);

        // Limelight setup
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(GOAL_PIPELINE);
        limelight.start();

        telemetry.addData("Aiming at", "BLUE goal");
        telemetry.update();
        waitForStart();

        boolean wasLinedUp = false;

        while (opModeIsActive()) {

            // ----- 1. Read the Limelight -----
            LLResult result = limelight.getLatestResult();
            boolean seesGoal = result != null && result.isValid()
                    && !result.getFiducialResults().isEmpty();

            double tx = 0;
            if (seesGoal) {
                tx = result.getTx();   // degrees left(-) / right(+) of center
            }

            // ----- 2. Driver input -----
            double forward = -gamepad1.left_stick_y;
            double right   =  gamepad1.left_stick_x;
            double rotate  =  gamepad1.right_stick_x;

            // ----- 3. Auto-aim while LEFT TRIGGER is held -----
            boolean aiming = gamepad1.left_trigger > 0.8;
            boolean linedUp = seesGoal && Math.abs(tx) < AIM_TOLERANCE;
            double aimTurn = 0;

            if (aiming && seesGoal) {
                if (linedUp) {
                    rotate = 0;   // close enough: stop turning
                } else {
                    // Turn toward the goal: harder when far off, never weaker than AIM_MIN_TURN
                    double turn = tx * AIM_KP + Math.copySign(AIM_MIN_TURN, tx);
                    rotate = Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
                    aimTurn = rotate;
                }

                // Rumble once at the moment it becomes lined up
                if (linedUp && !wasLinedUp) {
                    gamepad1.rumble(200);
                }
            }
            wasLinedUp = aiming && linedUp;

            drive(forward, right, rotate);

            // ----- 4. Show everything on the Driver Station -----
            telemetry.addData("Alliance", "BLUE");
            telemetry.addData("Sees goal", seesGoal);
            if (seesGoal) {
                telemetry.addData("Tags seen", result.getFiducialResults().size());
                telemetry.addData("tx (deg)", "%.1f   (- = goal is left, + = goal is right)", tx);
            }
            telemetry.addData("Aiming (left trigger)", aiming);
            telemetry.addData("Aim turn power", "%.2f", aimTurn);
            telemetry.addData("LINED UP", linedUp ? "YES" : "no");
            telemetry.update();
        }

        limelight.stop();
    }

    // Same drive math as your motor_test
    public void drive(double forward, double right, double rotate) {
        double frontLeftPower  = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower  = forward + right - rotate;
        double backLeftPower   = forward - right + rotate;

        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setPower(MAX_SPEED * (frontLeftPower / maxPower));
        frontRightDrive.setPower(MAX_SPEED * (frontRightPower / maxPower));
        backLeftDrive.setPower(MAX_SPEED * (backLeftPower / maxPower));
        backRightDrive.setPower(MAX_SPEED * (backRightPower / maxPower));
    }
}
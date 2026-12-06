package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * LEAVE AUTO (timer based, no sensors)
 * 1. Drive FORWARD for FORWARD_TIME seconds
 * 2. Stop and pause briefly
 * 3. Drive BACK for FORWARD_TIME x BACK_MULTIPLIER seconds (a bit longer than forward,
 * so it's sure to get all the way back even if it slides or drives back slower)
 * 4. Stop
 *
 * All numbers are at the top so you can tune them after a test run.
 */
@Autonomous(name = "Leave Auto", group = "Auto")
public class LeaveAuto extends LinearOpMode {

    // ---------- Settings you can change ----------
    static final double DRIVE_POWER = 0.4; // slow + steady so the wheels don't slip
    static final double FORWARD_TIME = 0.8; // seconds driving forward
    static final double PAUSE_TIME = 0.3; // seconds stopped before coming back
    static final double BACK_MULTIPLIER = 1.15; // back = 15% longer than forward (overcompensate)
// ---------------------------------------------

    DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;

    @Override
    public void runOpMode() {

// Same names and directions as motor_test / NewMotorTest
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);

// BRAKE = stop right away instead of coasting, so the distances are repeatable
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Leave Auto ready. Press START.");
        telemetry.update();
        waitForStart();

// 1. Forward
        driveFor(DRIVE_POWER, FORWARD_TIME, "Driving forward");

// 2. Pause
        driveFor(0, PAUSE_TIME, "Pausing");

// 3. Back, a bit longer than forward
        driveFor(-DRIVE_POWER, FORWARD_TIME * BACK_MULTIPLIER, "Driving back");

// 4. Stop
        setAll(0);
        telemetry.addLine("Done");
        telemetry.update();
    }

    // Run all four wheels at the same power for a set time, then stop
    void driveFor(double power, double seconds, String status) {
        ElapsedTime timer = new ElapsedTime();
        setAll(power);
        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addData("Step", status);
            telemetry.addData("Time", "%.2f / %.2f s", timer.seconds(), seconds);
            telemetry.update();
        }
        setAll(0);
    }

    void setAll(double power) {
        frontLeftDrive.setPower(power);
        frontRightDrive.setPower(power);
        backLeftDrive.setPower(power);
        backRightDrive.setPower(power);
    }
}

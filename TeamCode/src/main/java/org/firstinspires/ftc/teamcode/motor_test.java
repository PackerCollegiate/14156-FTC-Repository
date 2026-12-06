package org.firstinspires.ftc.teamcode;/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * Gamepad 1 controls:
 *   Left stick      = drive / strafe
 *   Right stick X   = turn
 *   Hold LB         = field-relative drive
 *   A               = reset IMU yaw
 *   RB              = intake
 *   RB + LB         = eject
 *   Dpad Up         = flower arms UP
 *   Dpad Down       = flower arms DOWN
 *
 * front_right_drive in expansion 0
 * front_left_drive is 2
 * back_left_drive is 1
 * back_right_drive is 0
 */
@TeleOp(name = "motor_test", group = "Robot")
@Configurable
public class motor_test extends OpMode {
    // Drive motors
    DcMotor frontLeftDrive;
    DcMotor frontRightDrive;
    DcMotor backLeftDrive;
    DcMotor backRightDrive;

    // Intake motors
    DcMotor frontIntake;
    DcMotor backIntake;

    // Flower dropdown servos
    Servo left_drop;
    Servo right_drop;

    // Flower positions (public static so you can tune them live in Panels)
    public static double flowerUpPos = 0.45;
    public static double flowerDownPos = 0.21;
    public static double flowerOffset = 0.09;   // added to the left servo so both arms line up. pos = lower left arm

    double flowerPos;          // where the arms are being told to go right now
    boolean flowerIsDown = false;

    // IMU for field-relative driving
    IMU imu;

    @Override
    public void init() {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        frontIntake = hardwareMap.get(DcMotor.class, "frontIntake");
        backIntake = hardwareMap.get(DcMotor.class, "backIntake");

        left_drop = hardwareMap.get(Servo.class, "left_drop");
        right_drop = hardwareMap.get(Servo.class, "right_drop");
        right_drop.setDirection(Servo.Direction.REVERSE);

        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);

        imu = hardwareMap.get(IMU.class, "imu");
        // This needs to be changed to match the orientation on your robot
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        telemetry.addLine("Ready. Press Start.");
        telemetry.update();
    }

    @Override
    public void start() {
        // Runs once when Start is pressed: put the flower arms up so they don't flop
        flowerPos = flowerUpPos;
        flowerIsDown = false;
    }

    @Override
    public void loop() {
        // ----- IMU reset -----
        if (gamepad1.a) {
            imu.resetYaw();
        }

        // ----- Drive -----
        if (!gamepad1.left_bumper) {
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        } else {
            driveFieldRelative(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }

        // ----- Intake -----
        if (gamepad1.right_bumper && gamepad1.left_bumper) {
            telemetry.addLine("Eject");
            frontIntake.setPower(-1);
            backIntake.setPower(1);
        } else if (gamepad1.right_bumper) {
            telemetry.addLine("Intake");
            frontIntake.setPower(1);
            backIntake.setPower(-1);
        } else {
            frontIntake.setPower(0);   // nothing pressed → stop
            backIntake.setPower(0);
        }

        // ----- Flower dropdown -----
        if (gamepad1.dpad_up) {
            flowerPos = flowerUpPos;
            flowerIsDown = false;
        }
        if (gamepad1.dpad_down) {
            flowerPos = flowerDownPos;
            flowerIsDown = true;
        }
        right_drop.setPosition(flowerPos);
        left_drop.setPosition(flowerPos + flowerOffset);

        // ----- Telemetry -----
        telemetry.addData("Flower", flowerIsDown ? "DOWN" : "UP");
        telemetry.addData("Right servo", "%.3f", flowerPos);
        telemetry.addData("Left servo", "%.3f", flowerPos + flowerOffset);
        telemetry.update();
    }

    // This routine drives the robot field relative
    private void driveFieldRelative(double forward, double right, double rotate) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newRight, rotate);
    }

    // Thanks to FTC16072 for sharing this code!!
    public void drive(double forward, double right, double rotate) {
        rotate *= 0.65;
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        double maxPower = 1.0;
        double maxSpeed = 0.8;  // make this slower for outreaches

        // Keep all wheel powers in proportion and never above 1.0
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setPower(maxSpeed * (frontLeftPower / maxPower));
        frontRightDrive.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeftDrive.setPower(maxSpeed * (backLeftPower / maxPower));
        backRightDrive.setPower(maxSpeed * (backRightPower / maxPower));
    }
}
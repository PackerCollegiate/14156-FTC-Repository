package org.firstinspires.ftc.teamcode;

/* Copyright (c) 2025 FIRST. All rights reserved.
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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * ALL MANUAL (no Limelight). Gamepad 1 controls:
 * Left stick = drive / strafe
 * Right stick X = turn
 * Hold LB = field-relative drive
 * A = reset IMU yaw
 * RB = intake
 * RB + LB = eject
 * Dpad Up = flower arms UP
 * Dpad Down = flower arms DOWN
 *
 * Dpad Right / Left = launcher speed +50 / -50 RPM (shots short -> Right, long -> Left)
 * X = reset launcher speed back to the starting preset
 * Hold LEFT TRIGGER = SPIN UP the launcher early (no feeding) so it's ready when you shoot
 * Hold RIGHT TRIGGER = SHOOT: launcher spins to the target speed. Once it's at the right RPM
 * the GATE opens and the intake pushes balls through.
 *
 * GATE VERSION: a servo gate sits between the intake and the launcher. It stays CLOSED
 * unless you're shooting AND the launcher is at the right RPM.
 *
 * GATE TUNING (live, 15 degrees per press):
 * Y / B = gate OPEN position +15 / -15 degrees
 * Right / Left stick click = gate CLOSED position +15 / -15 degrees
 * Write the numbers from the screen into gateOpenPos / gateClosedPos when they're right.
 *
 * !!! TODO: GATE_NAME is a PLACEHOLDER. Change it to the real gate servo name, or this crashes at INIT.
 * !!! TODO: gateOpenPos / gateClosedPos are GUESSES. Find the real ones (tune live in Panels).
 * !!! TODO: presetRPM is a physics ESTIMATE. Test-shoot and tune it (Panels).
 *
 * front_right_drive in expansion 0
 * front_left_drive is 2
 * back_left_drive is 1
 * back_right_drive is 0
 */
@TeleOp(name = "NewMotorTest", group = "Robot")
@Configurable
public class NewMotorTest extends OpMode {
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
    public static double flowerDownPos = 0.19;
    public static double flowerOffset = 0.09; // added to the left servo so both arms line up

    double flowerPos; // where the arms are being told to go right now
    boolean flowerIsDown = false;

    // IMU for field-relative driving
    IMU imu;

    // ================= LAUNCHER (ALL MANUAL) =================
    DcMotorEx launcher;
    Servo gate;

    static final String pollen_gate = "gate"; // !!! TODO: real gate servo name
    public static double gateOpenPos = 0.0; // !!! TODO: find real position
    public static double gateClosedPos = 0.5; // !!! TODO: find real position

    // Live gate tuning: 15 degrees per press.
// Servo positions go 0.0 to 1.0 across the servo's full range, so 15 degrees = 15 / range.
    public static double gateStepDeg = 15;
    public static double servoRangeDeg = 300; // !!! TODO: goBILDA servo = 300, most standard servos = 180
    boolean lastY = false, lastB = false, lastRStick = false, lastLStick = false;

    // Speeds in MOTOR RPM (public static = tunable live in Panels)
// Physics estimate (3 in wheel, 1:1, 55 deg hood): about 2900-3300 RPM from 4-10 ft.
    public static double presetRPM = 3000; // starting speed; X goes back to this
    public static double rpmStep = 50; // per Dpad press (~1-4 in higher/lower at the HIVE)
    public static double minRPM = 2000; // never go below this
    public static double maxRPM = 5000; // never go above this

    public static double openWithin = 0.05; // GATE opens + FEED starts when RPM is within 5% of target
    public static double closeBeyond = 0.10; // GATE only closes again when more than 10% off
    public static double shootIntakePower = 1.0; // how hard the intake pushes balls while shooting

    static final double TICKS_PER_REV = 28.0; // encoder counts per MOTOR turn (bare motor = 28)

    // Launcher speed controller numbers, copied from launchtest
    public static double kP = 0.006, kD = 0.00002, kF = 0.00043;

    double targetRPM;
    double previousError = 0;
    boolean readyToFeed = false;
    boolean lastDpadRight = false, lastDpadLeft = false;
    ElapsedTime loopTimer = new ElapsedTime();
// =========================================================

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

// ----- Launcher -----
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // needed to measure RPM
        launcher.setDirection(DcMotor.Direction.FORWARD); // flip if it spins backward
        gate = hardwareMap.get(Servo.class, pollen_gate);

        targetRPM = presetRPM;
        telemetry.addLine("Ready. Press Start.");
        telemetry.update();
    }

    @Override
    public void start() {
// Runs once when Start is pressed: put the flower arms up so they don't flop
        flowerPos = flowerUpPos;
        flowerIsDown = false;
        gate.setPosition(gateClosedPos); // gate starts closed
        loopTimer.reset();
    }

    @Override
    public void loop() {
// ----- IMU reset -----
        if (gamepad1.a) {
            imu.resetYaw();
        }

// ----- Drive -----
        double rotate = gamepad1.right_stick_x * 0.5; // turning at half speed

        if (!gamepad1.left_bumper) {
            drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, rotate);
        } else {
            driveFieldRelative(-gamepad1.left_stick_y, gamepad1.left_stick_x, rotate);
        }

// ----- Launcher (ALL MANUAL) -----
// X = back to the starting preset
        if (gamepad1.x) targetRPM = presetRPM;

// Dpad: one tap = +/- 50 RPM, kept between minRPM and maxRPM
        if (gamepad1.dpad_right && !lastDpadRight) targetRPM = Math.min(maxRPM, targetRPM + rpmStep);
        if (gamepad1.dpad_left && !lastDpadLeft) targetRPM = Math.max(minRPM, targetRPM - rpmStep);
        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;

// ----- Gate tuning: 15 degrees per press -----
        double gateStep = gateStepDeg / servoRangeDeg;
        if (gamepad1.y && !lastY) gateOpenPos = clip(gateOpenPos + gateStep);
        if (gamepad1.b && !lastB) gateOpenPos = clip(gateOpenPos - gateStep);
        if (gamepad1.right_stick_button && !lastRStick) gateClosedPos = clip(gateClosedPos + gateStep);
        if (gamepad1.left_stick_button && !lastLStick) gateClosedPos = clip(gateClosedPos - gateStep);
        lastY = gamepad1.y;
        lastB = gamepad1.b;
        lastRStick = gamepad1.right_stick_button;
        lastLStick = gamepad1.left_stick_button;

        boolean shooting = gamepad1.right_trigger > 0.8;
        boolean spinning = shooting || gamepad1.left_trigger > 0.8; // LT = spin up early
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double actualRPM = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

        if (spinning) {
            double targetTicks = targetRPM / 60.0 * TICKS_PER_REV;
            double error = targetTicks - launcher.getVelocity();
            launcher.setPower(launcherPower(targetTicks, error, previousError, dt));
            previousError = error;
        } else {
            launcher.setPower(0);
            previousError = 0;
        }

// GATE: opens once the launcher is within 5% of target, only closes again past 10% off
// (the gap stops it slamming shut on a ball when the launcher dips for a moment).
        double off = Math.abs(actualRPM - targetRPM) / Math.max(targetRPM, 1);
        if (!shooting) readyToFeed = false;
        else if (off < openWithin) readyToFeed = true;
        else if (off > closeBeyond) readyToFeed = false;
        gate.setPosition(readyToFeed ? gateOpenPos : gateClosedPos);

// ----- Intake -----
        if (gamepad1.right_bumper && gamepad1.left_bumper) {
            frontIntake.setPower(-1);
            backIntake.setPower(1);
        } else if (gamepad1.right_bumper) {
            frontIntake.setPower(1);
            backIntake.setPower(-1);
        } else if (shooting && readyToFeed) {
// Shooting: gate is open, so the intake pushes balls through into the launcher
            frontIntake.setPower(shootIntakePower);
            backIntake.setPower(-shootIntakePower);
        } else {
            frontIntake.setPower(0); // nothing pressed -> stop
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
        telemetry.addData("TARGET SPEED (Dpad R+ / L-)", "%.0f RPM", targetRPM);
        telemetry.addData("Actual speed", "%.0f RPM", actualRPM);
        telemetry.addData("Preset (X to reset)", "%.0f RPM", presetRPM);
        telemetry.addData("Launcher", shooting ? "SHOOTING" : (spinning ? "SPINNING UP" : "off"));
        telemetry.addData("Gate", readyToFeed ? "OPEN" : "closed");
        telemetry.addData("Gate OPEN pos (Y+ / B-)", "%.3f (%.0f deg)", gateOpenPos, gateOpenPos * servoRangeDeg);
        telemetry.addData("Gate CLOSED pos (RS+ / LS-)", "%.3f (%.0f deg)", gateClosedPos, gateClosedPos * servoRangeDeg);
        if (shooting) telemetry.addData("Feed", readyToFeed ? "FEEDING" : "WAITING FOR SPEED");
        telemetry.addData("Intake", gamepad1.right_bumper && gamepad1.left_bumper ? "EJECT"
                : (gamepad1.right_bumper ? "IN" : (shooting && readyToFeed ? "FEEDING" : "off")));
        telemetry.addData("Flower", flowerIsDown ? "DOWN" : "UP");
        telemetry.addData("Right servo", "%.3f", flowerPos);
        telemetry.addData("Left servo", "%.3f", flowerPos + flowerOffset);
        telemetry.update();
    }

    // Keep a servo position between 0 and 1
    private double clip(double pos) {
        return Math.max(0.0, Math.min(1.0, pos));
    }

    // Launcher speed controller, same math as updatePDF in launchtest
    private double launcherPower(double targetTicksPerSec, double error, double prevError, double dt) {
        double P = kP * error;
        double D = 0;
        if (dt > 0) {
            D = kD * (error - prevError) / dt;
        }
        double F = kF * targetTicksPerSec;
        return Math.max(-1.0, Math.min(1.0, P + D + F));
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
// (the old "rotate *= 0.5" moved up into loop(), so it only slows the stick)
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        double maxPower = 1.0;
        double maxSpeed = 0.8; // make this slower for outreaches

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

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

/*
 * LIMELIGHT AIM BLUE
 * Drive + Limelight aiming at the BLUE goal (pipeline 3) + TWO launchers:
 * one for POLLEN (small ball, 2.8 in) and one for NECTAR (big ball, 3.6 in).
 * Both launchers spin at the same time, each at its own speed for the current distance.
 *
 * NOTE: there is a matching RED file. If you change a setting here, change it there too.
 *
 * GAMEPAD 1:
 *   Left stick          = drive / strafe
 *   Right stick         = turn
 *   Hold LEFT TRIGGER   = auto-aim at the goal (rumbles once when lined up)
 *   Launchers spin up AUTOMATICALLY at START and keep adjusting to the distance.
 *   LEFT BUMPER         = launchers OFF / back ON (to save battery or for safety)
 *   Hold RIGHT TRIGGER  = FIRE: feed motor pushes balls toward the launchers
 *   Hold RIGHT BUMPER   = intake belt IN
 *
 *   GATES: each launcher has a gate servo between the intake and the launcher.
 *   A gate only OPENS when its launcher is at the right RPM (measured by the encoder).
 *   If the RPM is wrong (too slow OR too fast), the gate stays CLOSED so no bad shots go out.
 *   Hold A              = intake belt OUT (spit balls back out)
 *   Y                   = switch between AUTO and CALIBRATE mode
 *
 *   AUTO mode (default): each launcher's speed comes from the distance:
 *                        RPM = SLOPE * distance + START   (separate numbers for each launcher)
 *   CALIBRATE mode: X = adjust POLLEN launcher, B = adjust NECTAR launcher,
 *                   D-PAD UP/DOWN = that launcher's speed +50 / -50 RPM.
 *                   Write down DISTANCE and RPM when shots score 3 in a row.
 *
 * !!! TODO: the MOTOR + GATE SERVO NAMES below are PLACEHOLDERS. Change them to the real
 * !!!       names in the robot configuration, or this crashes at INIT.
 * !!! TODO: GATE_OPEN / GATE_CLOSED servo positions are GUESSES. Find the real ones.
 * !!! TODO: the POLLEN and NECTAR coefficients are GUESSES. Replace after calibrating.
 */
@TeleOp(name = "Limelight Aim BLUE", group = "Test")
public class LimelightAimBlue extends LinearOpMode {

    // ---------- Settings you can change ----------
    static final int GOAL_PIPELINE = 3;   // BLUE goal

    static final double MAX_SPEED = 0.65;   // same slow-down you used in motor_test

    static final double AIM_KP        = 0.02; // turn strength per degree off target
    static final double AIM_MIN_TURN  = 0.05; // smallest turn, so it doesn't stall just short
    static final double AIM_MAX_TURN  = 0.4;  // fastest it will turn while aiming
    static final double AIM_TOLERANCE = 1.0;  // degrees: closer than this counts as lined up

    // !!! TODO: PLACEHOLDER NAMES. CHANGE THESE to match the robot configuration !!!
    static final String POLLEN_LAUNCHER_NAME = "pollen_launcher";  // TODO
    static final String NECTAR_LAUNCHER_NAME = "nectar_launcher";  // TODO
    static final String FEED_NAME            = "feed_motor";       // TODO: pushes balls into launchers
    static final String INTAKE_NAME          = "intake_motor";     // TODO: intake belt
    static final String POLLEN_GATE_NAME     = "pollen_gate";      // TODO: gate servo before pollen launcher
    static final String NECTAR_GATE_NAME     = "nectar_gate";      // TODO: gate servo before nectar launcher

    // !!! TODO: GUESSES. Find the real open/closed positions for each gate !!!
    static final double POLLEN_GATE_OPEN   = 0.0;   // TODO
    static final double POLLEN_GATE_CLOSED = 0.5;   // TODO
    static final double NECTAR_GATE_OPEN   = 0.0;   // TODO
    static final double NECTAR_GATE_CLOSED = 0.5;   // TODO

    // RPM = SLOPE * distance(in) + START       (same idea as last year's distanceToRPM)
    // !!! TODO: GUESSES. Both start as last year's numbers. REPLACE AFTER CALIBRATING !!!
    static final double POLLEN_SLOPE = 10.63;   // TODO: calibrate (extra RPM per inch)
    static final double POLLEN_START = 2197;    // TODO: calibrate (RPM at 0 in)
    static final double NECTAR_SLOPE = 10.63;   // TODO: calibrate. Different launcher + heavier ball,
    static final double NECTAR_START = 2197;    // TODO: calibrate  so it will need its own numbers

    static final double START_RPM     = 2800;  // speed used before the goal has been seen
    static final double RPM_STEP      = 50;    // change per D-pad press in CALIBRATE mode
    // RPM is "good" when it's close to the target. Two different limits (on purpose):
    static final double OPEN_WITHIN  = 0.05;   // gate OPENS when RPM is within 5% of target
    static final double CLOSE_BEYOND = 0.10;   // gate only CLOSES again when RPM is more than 10% off
    static final double FEED_POWER    = 1.0;   // change to -1.0 if the feed motor pushes the wrong way
    static final double INTAKE_POWER  = 1.0;   // change to -1.0 if the belt runs the wrong way
    static final double TICKS_PER_REV = 28.0;  // encoder counts per motor turn (same as launchtest)

    // Launcher speed controller numbers, copied from launchtest (both launchers start the same)
    static final double kP = 0.006, kD = 0.00002, kF = 0.00043, offsetF = 0.0;
    // ---------------------------------------------

    DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;

    // Each launcher remembers its own last error for the speed controller
    double pollenPreviousError = 0;
    double nectarPreviousError = 0;

    @Override
    public void runOpMode() {

        // Same motor names and directions as your motor_test
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);

        // Launchers, feed motor, intake belt (TODO: names above are placeholders!)
        DcMotorEx pollenLauncher = hardwareMap.get(DcMotorEx.class, POLLEN_LAUNCHER_NAME);
        DcMotorEx nectarLauncher = hardwareMap.get(DcMotorEx.class, NECTAR_LAUNCHER_NAME);
        DcMotor feed   = hardwareMap.get(DcMotor.class, FEED_NAME);
        DcMotor intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        Servo pollenGate = hardwareMap.get(Servo.class, POLLEN_GATE_NAME);
        Servo nectarGate = hardwareMap.get(Servo.class, NECTAR_GATE_NAME);
        pollenLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);  // needed to measure RPM
        nectarLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenLauncher.setDirection(DcMotor.Direction.FORWARD);     // flip if it spins backward
        nectarLauncher.setDirection(DcMotor.Direction.FORWARD);     // flip if it spins backward

        // Limelight setup
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(GOAL_PIPELINE);
        limelight.start();

        telemetry.addData("Aiming at", "BLUE goal");
        telemetry.update();
        waitForStart();

        boolean wasLinedUp = false;
        boolean launchersOn = true;        // always spooled: launchers start ON at START
        boolean calibrateMode = false;
        boolean adjustingNectar = false;   // CALIBRATE mode: which launcher the D-pad changes

        double pollenAutoRPM = START_RPM;  // keep the last good values if the goal goes out of view
        double nectarAutoRPM = START_RPM;
        double pollenCalRPM = START_RPM;
        double nectarCalRPM = START_RPM;

        boolean pollenGateOpen = false;
        boolean nectarGateOpen = false;

        boolean lastBumper = false, lastUp = false, lastDown = false, lastY = false;
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {

            // ----- 1. Read the Limelight -----
            LLResult result = limelight.getLatestResult();
            boolean seesGoal = result != null && result.isValid()
                    && !result.getFiducialResults().isEmpty();

            double tx = 0;
            double distanceIn = 0;
            if (seesGoal) {
                tx = result.getTx();   // degrees left(-) / right(+) of center

                // 3D position of the tag from the camera, in meters
                Pose3D tag = result.getFiducialResults().get(0).getTargetPoseCameraSpace();
                double x = tag.getPosition().x;
                double y = tag.getPosition().y;
                double z = tag.getPosition().z;
                distanceIn = Math.sqrt(x * x + y * y + z * z) * 39.37;   // meters -> inches
            }

            // ----- 2. Driver input -----
            double forward = -gamepad1.left_stick_y;
            double right   =  gamepad1.left_stick_x;
            double rotate  =  gamepad1.right_stick_x;

            // ----- 3. Auto-aim while left trigger is held -----
            boolean aiming = gamepad1.left_trigger > 0.8;
            boolean linedUp = seesGoal && Math.abs(tx) < AIM_TOLERANCE;

            if (aiming && seesGoal) {
                if (linedUp) {
                    rotate = 0;   // close enough: stop turning
                } else {
                    // Turn toward the goal: harder when far off, never weaker than AIM_MIN_TURN
                    double turn = tx * AIM_KP + Math.copySign(AIM_MIN_TURN, tx);
                    rotate = Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
                }

                // Rumble once at the moment it becomes lined up
                if (linedUp && !wasLinedUp) {
                    gamepad1.rumble(200);
                }
            }
            wasLinedUp = aiming && linedUp;

            drive(forward, right, rotate);

            // ----- 4. Buttons -----
            // "&& !last..." = react once per press, not every loop while held
            if (gamepad1.left_bumper && !lastBumper) launchersOn = !launchersOn;
            if (gamepad1.y && !lastY) calibrateMode = !calibrateMode;
            if (gamepad1.x) adjustingNectar = false;   // CALIBRATE: adjust POLLEN launcher
            if (gamepad1.b) adjustingNectar = true;    // CALIBRATE: adjust NECTAR launcher

            if (calibrateMode && gamepad1.dpad_up && !lastUp) {
                if (adjustingNectar) nectarCalRPM += RPM_STEP; else pollenCalRPM += RPM_STEP;
            }
            if (calibrateMode && gamepad1.dpad_down && !lastDown) {
                if (adjustingNectar) nectarCalRPM = Math.max(0, nectarCalRPM - RPM_STEP);
                else                 pollenCalRPM = Math.max(0, pollenCalRPM - RPM_STEP);
            }
            lastBumper = gamepad1.left_bumper;
            lastY = gamepad1.y;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            // ----- 5. Target speed for each launcher -----
            if (seesGoal) {
                pollenAutoRPM = (POLLEN_SLOPE * distanceIn) + POLLEN_START;
                nectarAutoRPM = (NECTAR_SLOPE * distanceIn) + NECTAR_START;
            }
            double pollenTarget = calibrateMode ? pollenCalRPM : pollenAutoRPM;
            double nectarTarget = calibrateMode ? nectarCalRPM : nectarAutoRPM;

            // ----- 6. Run both launchers -----
            double dt = loopTimer.seconds();
            loopTimer.reset();
            double pollenRPM = pollenLauncher.getVelocity() * 60.0 / TICKS_PER_REV;
            double nectarRPM = nectarLauncher.getVelocity() * 60.0 / TICKS_PER_REV;

            if (launchersOn) {
                double pollenTicks = pollenTarget / 60.0 * TICKS_PER_REV;
                double nectarTicks = nectarTarget / 60.0 * TICKS_PER_REV;

                double pollenError = pollenTicks - pollenLauncher.getVelocity();
                double nectarError = nectarTicks - nectarLauncher.getVelocity();
                pollenLauncher.setPower(launcherPower(pollenTicks, pollenError, pollenPreviousError, dt));
                nectarLauncher.setPower(launcherPower(nectarTicks, nectarError, nectarPreviousError, dt));
                pollenPreviousError = pollenError;
                nectarPreviousError = nectarError;
            } else {
                pollenLauncher.setPower(0);
                nectarLauncher.setPower(0);
                pollenPreviousError = 0;
                nectarPreviousError = 0;
            }

            // ----- 7. Gates: open only when that launcher's RPM is good -----
            // How far off is each launcher? (0.03 = 3% off, works for too slow AND too fast)
            double pollenOff = Math.abs(pollenRPM - pollenTarget) / Math.max(pollenTarget, 1);
            double nectarOff = Math.abs(nectarRPM - nectarTarget) / Math.max(nectarTarget, 1);

            // Open at 5% off, but don't close until 10% off. Why two limits: when a ball goes
            // through, the launcher slows down a little for a moment. With one limit, the gate
            // would slam shut on the ball. The gap lets it ride through that small dip.
            if (!launchersOn)                       pollenGateOpen = false;
            else if (pollenOff < OPEN_WITHIN)       pollenGateOpen = true;
            else if (pollenOff > CLOSE_BEYOND)      pollenGateOpen = false;

            if (!launchersOn)                       nectarGateOpen = false;
            else if (nectarOff < OPEN_WITHIN)       nectarGateOpen = true;
            else if (nectarOff > CLOSE_BEYOND)      nectarGateOpen = false;

            pollenGate.setPosition(pollenGateOpen ? POLLEN_GATE_OPEN : POLLEN_GATE_CLOSED);
            nectarGate.setPosition(nectarGateOpen ? NECTAR_GATE_OPEN : NECTAR_GATE_CLOSED);

            // ----- 8. Feed + intake -----
            // The gates protect each launcher, so the feed can run when EITHER gate is open.
            // A ball for a launcher that isn't ready just waits at its closed gate.
            boolean fire = gamepad1.right_trigger > 0.8;
            boolean anyGateOpen = pollenGateOpen || nectarGateOpen;
            feed.setPower(fire && anyGateOpen ? FEED_POWER : 0);

            if (gamepad1.right_bumper) {
                intake.setPower(INTAKE_POWER);      // belt in
            } else if (gamepad1.a) {
                intake.setPower(-INTAKE_POWER);     // belt out
            } else {
                intake.setPower(0);
            }

            // ----- 9. Show everything on the Driver Station -----
            telemetry.addData("Alliance", "BLUE");
            telemetry.addData("Sees goal", seesGoal);
            if (seesGoal) {
                telemetry.addData("Tags seen", result.getFiducialResults().size());
                telemetry.addData("tx (deg)", "%.1f", tx);
                telemetry.addData("Distance (in)", "%.1f", distanceIn);
            }
            telemetry.addData("LINED UP", linedUp ? "YES" : "no");

            telemetry.addLine("----- LAUNCHERS -----");
            telemetry.addData("Mode (Y to switch)", calibrateMode ? "CALIBRATE" : "AUTO");
            telemetry.addData("Launchers", launchersOn ? "ON" : "off");
            telemetry.addData("POLLEN target / actual", "%.0f / %.0f RPM", pollenTarget, pollenRPM);
            telemetry.addData("NECTAR target / actual", "%.0f / %.0f RPM", nectarTarget, nectarRPM);
            telemetry.addData("POLLEN gate", pollenGateOpen ? "OPEN" : "closed");
            telemetry.addData("NECTAR gate", nectarGateOpen ? "OPEN" : "closed");
            if (fire) telemetry.addData("Fire", anyGateOpen ? "FEEDING" : "WAITING FOR SPEED");

            if (calibrateMode) {
                telemetry.addData("D-pad adjusts", adjustingNectar ? "NECTAR (X = pollen)" : "POLLEN (B = nectar)");
                if (seesGoal) {
                    telemetry.addData("WRITE DOWN", "%.1f in -> pollen %.0f, nectar %.0f",
                            distanceIn, pollenCalRPM, nectarCalRPM);
                }
            }
            telemetry.update();
        }

        limelight.stop();
    }

    // Launcher speed controller, same math as updatePDF in launchtest.
    // Each launcher passes in its own error and previous error, so they don't mix.
    private double launcherPower(double targetTicksPerSec, double error, double previousError, double dt) {
        double P = kP * error;
        double D = 0;
        if (dt > 0) {
            D = kD * (error - previousError) / dt;
        }
        double F = (kF * targetTicksPerSec) + offsetF;

        double output = P + D + F;
        return Math.max(-1.0, Math.min(1.0, output));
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
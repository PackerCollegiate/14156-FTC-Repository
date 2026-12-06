package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Servo position tuner.
 *   LEFT servo:  Dpad Up = +step   Dpad Down = -step
 *   RIGHT servo: Y       = +step   A         = -step
 *   X = switch step size (coarse 0.05 / fine 0.01)
 * Write down the numbers shown on the Driver Hub.
 */
@TeleOp(name = "Servo Tuner", group = "Tuning")
public class FlowerDropdownTeleOp extends LinearOpMode {

    // Starting positions: your current UP values, so the arms don't jump somewhere unexpected
    double leftPos = 0.5;
    double rightPos = 0.0;

    double step = 0.05;

    // Remember last loop's button states so one press = one step
    boolean lastDpadUp, lastDpadDown, lastY, lastA, lastX;

    @Override
    public void runOpMode() {
        Servo left_drop = hardwareMap.get(Servo.class, "left_drop");
        Servo right_drop = hardwareMap.get(Servo.class, "right_drop");

        telemetry.addLine("Ready. Press Start.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Left servo
            if (pressed(gamepad1.dpad_up, lastDpadUp)){
                leftPos = nudge(leftPos, +step);
                left_drop.setPosition(leftPos);
            }
            if (pressed(gamepad1.dpad_down, lastDpadDown)) {
                leftPos = nudge(leftPos, -step);
                left_drop.setPosition(leftPos);
            }

            // Right servo
            if (pressed(gamepad1.y, lastY)) {
                rightPos = nudge(rightPos, +step);
                right_drop.setPosition(rightPos);
            }
            if (pressed(gamepad1.a, lastA)) {
                rightPos = nudge(rightPos, -step);
                right_drop.setPosition(rightPos);
            }

            // Step size
            if (pressed(gamepad1.x, lastX)) step = (step == 0.02) ? 0.001 : 0.02;

            // Save button states for next loop
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;
            lastY = gamepad1.y;
            lastA = gamepad1.a;
            lastX = gamepad1.x;

            telemetry.addData("LEFT  pos", "%.2f   (Dpad Up/Down)", leftPos);
            telemetry.addData("RIGHT pos", "%.2f   (Y / A)", rightPos);
            telemetry.addData("Step", "%.2f   (X to change)", step);
            telemetry.update();
        }
    }

    /** Adds amount to pos, keeping it between 0 and 1. */
    private double nudge(double pos, double amount) {
        return Range.clip(pos + amount, 0.0, 1.0);
    }

    /** True only on the loop where the button goes from not-pressed to pressed. */
    private boolean pressed(boolean now, boolean before) {
        return now && !before;
    }
}
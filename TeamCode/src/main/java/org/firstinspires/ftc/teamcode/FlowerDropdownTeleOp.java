package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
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
@Configurable
public class FlowerDropdownTeleOp extends LinearOpMode {

    // Starting positions: your current UP values, so the arms don't jump somewhere unexpected
    public static double flowerPos = 0;
    public static double flowerUpPos = 0.45;
    public static double flowerOffset = 0.09;
    public static double flowerDownPos = 0.19;

    double step = 0.05;

    // Remember last loop's button states so one press = one step
    boolean lastDpadUp, lastDpadDown, lastY, lastA, lastX;

    @Override
    public void runOpMode() {
        Servo left_drop = hardwareMap.get(Servo.class, "left_drop");
        Servo right_drop = hardwareMap.get(Servo.class, "right_drop");
        right_drop.setDirection(Servo.Direction.REVERSE);

        telemetry.addLine("Ready. Press Start.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Left servo
            if (pressed(gamepad1.dpad_up, lastDpadUp)){
                flowerPos = flowerUpPos;
            }
            if (pressed(gamepad1.dpad_down, lastDpadDown)) {
                flowerPos = flowerDownPos;
            }
            right_drop.setPosition(flowerPos);
            left_drop.setPosition(flowerPos+flowerOffset);

            // Step size
//            if (pressed(gamepad1.x, lastX)) step = (step == 0.02) ? 0.001 : 0.02;
//
//            // Save button states for next loop
//            lastDpadUp = gamepad1.dpad_up;
//            lastDpadDown = gamepad1.dpad_down;
//            lastY = gamepad1.y;
//            lastA = gamepad1.a;
//            lastX = gamepad1.x;
//
//            telemetry.addData("Step", "%.2f   (X to change)", step);
//            telemetry.update();
        }
    }


    /** True only on the loop where the button goes from not-pressed to pressed. */
    private boolean pressed(boolean now, boolean before) {
        return now && !before;
    }
}
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * BIOBUZZ flower dropdown.
 * Dpad down = drop into the flower
 * Dpad up   = bring it back up
 * Robot config names: "leftDrop", "rightDrop"
 */
@TeleOp(name = "BIOBUZZ Flower Dropdown", group = "Mechanisms")
public class FlowerDropdownTeleOp extends LinearOpMode {

    static final double UP_POS = 0.15;    // folded up (change to fit robot) m
    static final double DOWN_POS = 0.55;  // in the flower (change to fit robot)

    @Override
    public void runOpMode() {
        Servo left_drop = hardwareMap.get(Servo.class, "left_drop");
        Servo right_drop = hardwareMap.get(Servo.class, "right_drop"); // do not face opposite ways

        boolean isDown = false;

        waitForStart();

        left_drop.setPosition(UP_POS);
        right_drop.setPosition(UP_POS);

        while (opModeIsActive()) {

            if (gamepad1.dpad_down) {        // drop it
                left_drop.setPosition(DOWN_POS);
                right_drop.setPosition(DOWN_POS);
                isDown = true;
            }

            if (gamepad1.dpad_up) {          // bring it up
                left_drop.setPosition(UP_POS);
                right_drop.setPosition(UP_POS);
                isDown = false;
            }

            telemetry.addData("Dropdown", isDown ? "DOWN" : "UP");
            telemetry.update();
        }
    }
}
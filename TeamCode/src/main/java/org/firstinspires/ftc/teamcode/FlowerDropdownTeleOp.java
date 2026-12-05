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

    static final double UP_POS = 0.15;    // folded up (change to fit your robot) m
    static final double DOWN_POS = 0.55;  // in the flower (change to fit your robot)

    @Override
    public void runOpMode() {
        Servo leftDrop = hardwareMap.get(Servo.class, "leftDrop");
        Servo rightDrop = hardwareMap.get(Servo.class, "rightDrop");
        rightDrop.setDirection(Servo.Direction.REVERSE); // servos face opposite ways

        boolean isDown = false;

        waitForStart();

        leftDrop.setPosition(UP_POS);
        rightDrop.setPosition(UP_POS);

        while (opModeIsActive()) {

            if (gamepad1.dpad_down) {        // drop it
                leftDrop.setPosition(DOWN_POS);
                rightDrop.setPosition(DOWN_POS);
                isDown = true;
            }

            if (gamepad1.dpad_up) {          // bring it up
                leftDrop.setPosition(UP_POS);
                rightDrop.setPosition(UP_POS);
                isDown = false;
            }

            telemetry.addData("Dropdown", isDown ? "DOWN" : "UP");
            telemetry.update();
        }
    }
}
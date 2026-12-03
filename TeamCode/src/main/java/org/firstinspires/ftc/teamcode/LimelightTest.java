package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/*
 * LIMELIGHT TEST
 * Does not move the robot. It only shows what the Limelight sees on the
 * Driver Station screen, so we can check the camera before writing the aim code.
 *
 * Controls (gamepad 1):
 *   B = use the RED goal pipeline (2)
 *   X = use the BLUE goal pipeline (3)
 */
@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends LinearOpMode {

    // Must match the pipeline numbers you set up in the Limelight website
    static final int RED_PIPELINE = 2;
    static final int BLUE_PIPELINE = 3;

    @Override
    public void runOpMode() {

        // Find the Limelight by its name in the robot configuration ("limelight")
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // Ask the Limelight for new results 100 times per second
        limelight.setPollRateHz(100);

        // Start on the red pipeline, then turn the Limelight on
        int pipeline = RED_PIPELINE;
        limelight.pipelineSwitch(pipeline);
        limelight.start();

        telemetry.addLine("Ready. Press START.");
        telemetry.addLine("B = red goal, X = blue goal");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Switch pipelines only when the button asks for a different one
            if (gamepad1.b && pipeline != RED_PIPELINE) {
                pipeline = RED_PIPELINE;
                limelight.pipelineSwitch(pipeline);
            }
            if (gamepad1.x && pipeline != BLUE_PIPELINE) {
                pipeline = BLUE_PIPELINE;
                limelight.pipelineSwitch(pipeline);
            }

            telemetry.addData("Pipeline", pipeline == RED_PIPELINE ? "2 (RED goal)" : "3 (BLUE goal)");

            // Get the newest answer from the Limelight
            LLResult result = limelight.getLatestResult();

            // isValid() is true only when it actually sees a target
            if (result != null && result.isValid()) {
                telemetry.addData("Target", "YES");
                telemetry.addData("tx (left/right, deg)", "%.2f", result.getTx());
                telemetry.addData("ty (up/down, deg)", "%.2f", result.getTy());
                telemetry.addData("ta (size, %)", "%.2f", result.getTa());
                telemetry.addData("Age of data (ms)", result.getStaleness());

                // List every goal tag it can see right now
                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                StringBuilder ids = new StringBuilder();
                for (LLResultTypes.FiducialResult tag : tags) {
                    ids.append(tag.getFiducialId()).append(" ");
                }
                telemetry.addData("Tags seen", tags.size());
                telemetry.addData("Tag IDs", ids.toString());
            } else {
                telemetry.addData("Target", "none");
            }

            telemetry.update();
        }

        // Turn the Limelight off when the OpMode ends
        limelight.stop();
    }
}
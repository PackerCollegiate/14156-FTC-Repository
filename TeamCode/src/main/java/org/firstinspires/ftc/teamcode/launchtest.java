package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="Drive Test", group="Linear OpMode")
@Disabled
public class launchtest extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotorEx launchMotor = null;
    private DcMotorEx frontLeftDrive = null;
    private DcMotorEx frontRightDrive = null;
    private DcMotorEx backLeftDrive = null;
    private DcMotorEx backRightDrive =  null;
    private DcMotorEx frontIntake = null;
    private Servo servoGate = null;
    private CRServo servoIntake = null;
    //    private DcMotorEx leftExtension = null;
//    private DcMotorEx rightExtension = null;
    private double rpmTarget = 0;
    private double kP = 0.006;//how fast, acceleration
    private double kD = 0.00002;//slow down before gets there
    private double kF = 0.00043;//static friction
    private double offsetF = 0.0;
    private double previousError = 0;
    private boolean lastSpoolUp = false;
    private boolean SpoolOn = false;
    private boolean SlideState = false;
    private boolean lastSlide = false;
    private double aimingKp = 0.02; //Coefficient for autoAlign, can be modified (used again once Limelight is added)
    private enum IntakeState {
        idle,
        firstBall,
        recovery,
        secondBall
    }
    private IntakeState intakeState = IntakeState.idle;
    private ElapsedTime ballTimer = new ElapsedTime();
    private ElapsedTime recoveryTimer = new ElapsedTime();
    private double pushTime = 2.0; //Seconds for ball to be pushed, can be modified
    private double recoverTime = 1.0; //Servo rest time, can be modified
    private double idleRPM = 1500; //idleRPM setting, can be modified

    // TEMPORARY: with no camera, the launcher uses this fixed speed.
    // Tune it by test shots from your usual shooting spot.
    // The Limelight will replace this with distance-based RPM later.
    private double fixedRPM = 2800;


    @Override
    public void runOpMode() {

//        launchMotor = hardwareMap.get(DcMotorEx.class, "launch_motor");
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "back_right_drive");
//        frontIntake = hardwareMap.get(DcMotorEx.class, "front_intake");
//        servoIntake = hardwareMap.get(CRServo.class, "servo_intake");
//        servoGate = hardwareMap.get(Servo.class, "servo_gate");
//        servoGate.setPosition(0.86);

        // Extensions are not used anywhere yet, so they are turned off here.
        // If they are in your configuration and you need them, remove the // marks.
//        leftExtension = hardwareMap.get(DcMotorEx.class, "left_extension");
//        rightExtension = hardwareMap.get(DcMotorEx.class, "right_extension");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
//        launchMotor.setDirection(DcMotor.Direction.FORWARD);
//        launchMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        frontIntake.setDirection(DcMotor.Direction.REVERSE);

//        leftExtension.setDirection(DcMotor.Direction.REVERSE); //check
//        rightExtension.setDirection(DcMotor.Direction.FORWARD); //check
//
//        leftExtension.setTargetPosition(0);
//        rightExtension.setTargetPosition(0);
//
//        leftExtension.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        leftExtension.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        leftExtension.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        rightExtension.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        rightExtension.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//        rightExtension.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//        leftExtension.setPower(0.4);
//        rightExtension.setPower(0.4);

        telemetry.addData("Status", "Initialized!");
        telemetry.update();

        waitForStart();
        runtime.reset();

        float triggerPress = 0;
        double lastTime = runtime.seconds();


        while (opModeIsActive()) {

            double now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;
            triggerPress = gamepad1.right_trigger;

            // LIMELIGHT GOES HERE LATER: it will set rpmTarget from distance.
            // For now, use the fixed speed.
            rpmTarget = fixedRPM;


            // Driving Control
            double max;
            double axial   = -gamepad1.left_stick_y * 0.7;
            double lateral =  gamepad1.left_stick_x * 0.85;
            double yaw     =  gamepad1.right_stick_x * 0.6;

            // Auto-Alignment: removed with the webcam. LIMELIGHT GOES HERE LATER.

            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            // WHEEL TEST (GAMEPAD 2, robot on blocks): hold a button to spin ONE wheel slowly.
            // X = front left, Y = front right, A = back left, B = back right.
            // Uses gamepad 2 so it can't clash with the driver's buttons on gamepad 1.
            if (gamepad2.x || gamepad2.y || gamepad2.a || gamepad2.b) {
                double testPower = 0.3;
                frontLeftPower  = gamepad2.x ? testPower : 0;
                frontRightPower = gamepad2.y ? testPower : 0;
                backLeftPower   = gamepad2.a ? testPower : 0;
                backRightPower  = gamepad2.b ? testPower : 0;
                telemetry.addData("WHEEL TEST", "X=FL  Y=FR  A=BL  B=BR");
            }

            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // Mid-Stage Intake Variables
//            double IntakePower = gamepad1.left_trigger;
//            boolean Eject = gamepad1.left_bumper;
//            boolean SpoolUp = gamepad1.x;
//
//            boolean Slide = gamepad1.dpad_up;
//
//            // RPM Conversions
//            double velocityTarget = (rpmTarget / 60.0) * 28.0;
//            double actualVelocity = launchMotor.getVelocity();
//            double actualRPM = (actualVelocity * 60.0) / 28.0;
//
//            // Idle RPM Toggle Control
//            if (SpoolUp && !lastSpoolUp) {
//                SpoolOn = !SpoolOn;
//            }
//
//            // Extension Toggle Control
//            if (Slide && !lastSlide) {
//                SlideState = !SlideState;
//            }
//
//            // Launch Motor Control
//            if (triggerPress > 0.8) {
//                double power = updatePDF(velocityTarget, actualRPM, dt);
//                launchMotor.setPower(power);
//                telemetry.addData("Power", "%.1f", power);
//            } else if (SpoolOn) {
//                double idleTarget = (idleRPM / 60) * 28.0;
//                double power = updatePDF(idleTarget, actualRPM, dt);
//                launchMotor.setPower(power);
//                telemetry.addData("Power (idle)", "%.1f", power);
//            } else {
//                launchMotor.setPower(0);
//                previousError = 0;
//            }
//
//            telemetry.addData("RPM Target", "%.1f", rpmTarget);
//            telemetry.addData("RPM Actual", "%.1f", actualRPM);

            //  Intake Control
//            if (IntakePower > 0.8) { // Might take this out
//                servoIntake.setPower(1.0);
//                frontIntake.setPower(1.0);
//                intakeState = intakeState.idle;
//            } else if (Eject) {
//                servoIntake.setPower(-1.0);
//                frontIntake.setPower(-1.0);
//                intakeState = intakeState.idle;
//            }
//            else if (triggerPress > 0.8) {
//                switch (intakeState) {
//                    case idle:
//                        if (actualRPM > 0.9 * rpmTarget) {
//                            // Start pushing first ball
//                            intakeState = intakeState.firstBall;
//                            ballTimer.reset();
//                            servoIntake.setPower(1.0);
//                            frontIntake.setPower(0.7);
//                            servoGate.setPosition(1); // Gate Up (0.38 for new gate)
//                        } else {
//                            servoIntake.setPower(0);
//                            frontIntake.setPower(0);
//                            servoGate.setPosition(0.86); // Gate Down
//                        }
//                        break;
//
//                    case firstBall:
//                        if (ballTimer.seconds() > pushTime) {
//                            // First ball pushed, wait for launcher recovery
//                            intakeState = intakeState.recovery;
//                            servoIntake.setPower(1);
//                            frontIntake.setPower(1);
//                            servoGate.setPosition(0.86); // Gate Down
//                            recoveryTimer.reset();
//                        }
//                        break;
//
//                    case recovery:
//                        if (actualRPM > 0.95 * rpmTarget //recovery point %
////                                && recoveryTimer.seconds() > recoverTime
//                        ) {
//                            // Launcher back to speed, push second ball
//                            intakeState = intakeState.secondBall;
//                            ballTimer.reset();
//                        }
//                        break;
//
//                    case secondBall:
//                        servoIntake.setPower(1.0);
//                        frontIntake.setPower(0.7);
//                        servoGate.setPosition(1); // Gate Up (0.38 for new gate)
//                        //Gate Up
//                        if (ballTimer.seconds() > pushTime) {
//                            // Done, go back to idle
//                            intakeState = intakeState.idle;
//                            servoIntake.setPower(0);
//                            frontIntake.setPower(0);
//                            servoGate.setPosition(0.86); // Gate Down
//                        }
//                        break;
//                }
//                telemetry.addData("Intake State", intakeState.toString());
//            } else {
//                servoIntake.setPower(0);
//                frontIntake.setPower(0);
//                servoGate.setPosition(0.86);
//                intakeState = intakeState.idle;
//            }

            // Extension Control
//            slidePos(SlideState ? 2000 : 0);
//            syncSlides();
//
//            lastSpoolUp = SpoolUp;
//            lastSlide = Slide;
//
//            telemetry.addData("Servo Position", servoGate.getPosition());
////            telemetry.addData("Slide Position", leftExtension.getCurrentPosition());
////            telemetry.addData("Slide Position", rightExtension.getCurrentPosition());
//            telemetry.update();
        }
    }

    private double distanceToRPM(double d) {
        return (10.63 * d) + 2197;
    }
    private double updatePDF(double targetTicksPerSec, double actualRPM, double dt) {

        // Convert actual RPM → ticks/sec so units match
        double actualTicksPerSec = (actualRPM / 60.0) * 28.0;

        // Error in ticks/sec
        double error = targetTicksPerSec - actualTicksPerSec;

        // --- PID terms ---
        double P = kP * error;

        double D = 0;
        if (dt > 0) {
            D = kD * (error - previousError) / dt;
        }

        // Feedforward based on target velocity
        double F = (kF * targetTicksPerSec) + offsetF;

        previousError = error;

        double output = P + D + F;
        output = Math.max(-1.0, Math.min(1.0, output));
        return output;
    }
//    private void slidePos (int target) {
//        leftExtension.setTargetPosition(target);
//        rightExtension.setTargetPosition(target);
//    }
//    private void syncSlides() {
//        int leftPos    = leftExtension.getCurrentPosition();
//        int rightPos   = rightExtension.getCurrentPosition();
//        int target     = leftExtension.getTargetPosition();
//
//        boolean atTarget = Math.abs(leftPos - target) < 20
//                && Math.abs(rightPos - target) < 20;
//
//        double basePower = atTarget ? 0.4 : 0.9;
//
//        int drift = leftPos - rightPos;
//        if (Math.abs(drift) > 25) {
//            if (drift > 0) {
//                leftExtension.setPower(Math.max(0.0, basePower - 0.08));
//                rightExtension.setPower(Math.min(1.0, basePower + 0.08));
//            } else {
//                leftExtension.setPower(Math.min(1.0, basePower + 0.08));
//                rightExtension.setPower(Math.max(0.0, basePower - 0.08));
//            }
//        } else {
//            leftExtension.setPower(basePower);
//            rightExtension.setPower(basePower);
//        }
//    }
}
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

// Limelight Imports
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

@TeleOp
public class LimelightTurret extends LinearOpMode {
    // Hardware
    private DcMotorEx turretMotor;
    private DcMotorEx launcher;
    private DcMotorEx elevate;
    private DcMotorEx intake;
    private Servo hood;

    // Limelight
    private Limelight3A limelight;

    private int waveTargetB = 500;
    private int waveTargetA = 0;
    private ElapsedTime waveTimer = new ElapsedTime();
    private boolean waveState = false;

    // PD Constants
    double Kp = 0.008;
    double Kd = 0.1;
    double lastError = 0;

    // In Limelight, we usually switch "Pipelines" to change targets
    // Assume Pipeline 0 is Blue AprilTags and Pipeline 1 is Red
    int targetPipeline = 5;

    private final double HOMING_VELOCITY_THRESHOLD = 50.0;
    private final double HOMING_POWER = 0.2;
    ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {

        // 1. Initialize Motors
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        elevate = hardwareMap.get(DcMotorEx.class, "elevate");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        hood = hardwareMap.get(Servo.class, "hood");

        // 2. Initialize Limelight
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(80); // Limelight can poll faster than webcams
        limelight.pipelineSwitch(0); // Start with pipeline 0
        limelight.start();

        telemetry.addLine("Limelight Initialized");
        telemetry.update();

        waitForStart();

        // --- HOMING PROCEDURE ---
        // --- HOMING PROCEDURE ---
        turretMotor.setPower(-HOMING_POWER);

        // 1. Give the motor time to actually start moving (avoid the 0 velocity start)
                sleep(250);

        // 2. Now check if velocity drops below the threshold
                while (opModeIsActive() && Math.abs(turretMotor.getVelocity()) > HOMING_VELOCITY_THRESHOLD) {
                    telemetry.addData("Homing Status", "Moving to Hard Stop...");
                    telemetry.addData("Current Velocity", turretMotor.getVelocity());
                    telemetry.update();
                }

        // 3. Stop and Reset
        turretMotor.setPower(0);
        sleep(100); // Let things settle
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        while (opModeIsActive()) {
            hood.setPosition(0.0);

            // Switching Pipelines instead of just ID tracking
            if (gamepad1.circleWasPressed()) {
                targetPipeline -= 1; // Set to your Blue Pipeline
                limelight.pipelineSwitch(targetPipeline);
            } else if (gamepad1.squareWasPressed()){
                targetPipeline += 1; // Set to your Red Pipeline
                limelight.pipelineSwitch(targetPipeline);
            }/*

            if (gamepad1.dpadDownWasPressed()) {
                Kp -= 0.0005;
            } else if (gamepad1.dpadUpWasPressed()) {
                Kp += 0.0005;
            }
            if (gamepad1.dpadRightWasPressed()) {
                Kd -= 0.0005;
            } else if (gamepad1.dpadLeftWasPressed()) {
                Kd += 0.0005;
            }*/


            launcher.setPower(gamepad1.right_stick_y);
            elevate.setPower(gamepad1.left_stick_y);
            intake.setPower(gamepad1.left_stick_y);

            // 3. Limelight Tracking Logic
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                // 'tx' is the horizontal offset from the crosshair
                double error = Math.round(result.getTx());
                double dt = timer.seconds();
                timer.reset();

                // PD Calculation
                double derivative = (error - lastError) / dt;
                // Using your original 1.2 power scaling for snappier response
                double pidOutput = (Math.signum(error) * Math.pow(Math.abs(error), 1.2) * Kp) + (derivative * Kd);

                if (Math.abs(error) < 1.5) { // Tightened tolerance for Limelight precision
                    turretMotor.setPower(0);
                } else {
                    turretMotor.setPower(-(Range.clip(pidOutput, -0.6, 0.6)));
                }
                lastError = error;

                telemetry.addData("Target", "LOCKED");
                telemetry.addData("TX", error);
            } else {
                turretMotor.setPower(0);
                timer.reset();
                telemetry.addData("Target", "LOST");
            }

            telemetry.addData("Pipeline", targetPipeline);
            telemetry.addData("Launch Pwr", gamepad1.right_stick_y);
            telemetry.addData("Kp", Kp);
            telemetry.addData("Kd", Kd);
            telemetry.update();
        }

        // Clean up
        limelight.stop();
    }
}
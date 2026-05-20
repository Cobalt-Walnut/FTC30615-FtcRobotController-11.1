package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;

@TeleOp
public class LauncherTuner extends LinearOpMode {

    // =========================
    // HARDWARE
    // =========================
    private DcMotorEx launcher;
    private DcMotorEx elevate;
    private DcMotorEx intake;
    private Servo hood;
    private DcMotorEx turretMotor;
    private Limelight3A limelight;

    // =========================
    // SHOOTER CONTROL
    // =========================
    private double targetVelo = 1650;
    private double hoodPosition = 0.5;

    private final double VELO_STEP = 50;
    private final double HOOD_STEP = 0.01;

    private boolean upPrev, downPrev, leftPrev, rightPrev;

    // =========================
    // TURRET PID
    // =========================
    double Kp = 0.0078;
    double Kd = 0.00068;
    double deadband = 0.06;
    double errorTolerance = 1.0;
    double cameraOffsetDeg = -2.5; // tune this

    double lastError = 0;
    double derivative = 0;
    double predictedError = 0;

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime visionTimer = new ElapsedTime();

    @Override
    public void runOpMode() {

        // =========================
        // HARDWARE INIT
        // =========================
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        hood = hardwareMap.get(Servo.class, "hood");
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        elevate = hardwareMap.get(DcMotorEx.class, "elevate");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // launcher PIDF
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidf = new PIDFCoefficients(28.8, 0, 0, 14.7018);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // turret setup
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelight.start();

        telemetry.addLine("Launcher Tuner Ready (NO REGRESSION)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =========================
            // 🎮 INPUTS
            // =========================
            if (gamepad1.dpad_up && !upPrev) targetVelo += VELO_STEP;
            if (gamepad1.dpad_down && !downPrev) targetVelo -= VELO_STEP;

            if (gamepad1.dpad_right && !rightPrev) hoodPosition += HOOD_STEP;
            if (gamepad1.dpad_left && !leftPrev) hoodPosition -= HOOD_STEP;

            targetVelo = Range.clip(targetVelo, 0, 2300);
            hoodPosition = Range.clip(hoodPosition, 0.0, 1.0);

            upPrev = gamepad1.dpad_up;
            downPrev = gamepad1.dpad_down;
            leftPrev = gamepad1.dpad_left;
            rightPrev = gamepad1.dpad_right;

            // =========================
            // 📐 LIMELIGHT DISTANCE
            // =========================
            LLResult result = limelight.getLatestResult();

            double distanceCm = -1;
            double computedVelo = targetVelo;

            if (result != null && result.isValid()) {

                double ty = result.getTy();

                double mountAngle = 22;
                double cameraHeight = 33.0;
                double targetHeight = 75.0;

                double totalAngle = Math.toRadians(mountAngle + ty);
                distanceCm = (targetHeight - cameraHeight) / Math.tan(totalAngle);

                if (distanceCm < 0 || distanceCm > 500) {
                    distanceCm = -1;
                }


                // =========================
                // 🚀 SIMPLE VELOCITY LOGIC
                // =========================
                if (distanceCm > 0) {

                    if (distanceCm < 80) {
                        computedVelo = targetVelo-300;
                    }
                    else if (distanceCm < 200) {
                        computedVelo = targetVelo;
                    }
                    else {
                        computedVelo = targetVelo+200;
                    }
                }
            }

            // =========================
            // APPLY SHOOTER
            // =========================
            launcher.setVelocity(computedVelo);
            hood.setPosition(hoodPosition);

            // =========================
            // 🎯 TURRET
            // =========================
            updateTurret(result);

            // =========================
            // AUX
            // =========================
            elevate.setPower(gamepad1.left_stick_y);
            intake.setPower(gamepad1.left_stick_y);

            // =========================
            // 📊 TELEMETRY
            // =========================
            telemetry.addData("Distance (cm)", distanceCm);
            telemetry.addData("SeVelocity", computedVelo);
            telemetry.addData("Current Velocity", launcher.getVelocity());
            telemetry.addData("Hood (manual)", hoodPosition);
            telemetry.addData("tx Error", lastError);
            telemetry.update();
        }

        limelight.stop();
    }

    // =========================
    // 🎯 TURRET CONTROL
    // =========================
    public void updateTurret(LLResult result) {

        double dt = timer.seconds();
        timer.reset();

        if (result != null && result.isValid()) {

            double error = result.getTx() - cameraOffsetDeg;
            predictedError = error + derivative * 0.12;

            if (dt > 0.001) {
                double rawDerivative = (error - lastError) / dt;
                derivative = 0.7 * derivative + 0.3 * rawDerivative;
            }

            double pOutput = Math.signum(predictedError)
                    * Math.pow(Math.abs(predictedError), 1.1) * Kp;

            double scaledKd = Kd / (1 + Math.abs(error));
            double dOutput = derivative * scaledKd;

            double output = pOutput + dOutput;

            if (Math.abs(error) < errorTolerance) {
                turretMotor.setPower(0);
            } else {
                output = Range.clip(output, -0.85, 0.85);

                if (Math.abs(output) < deadband) {
                    output = Math.signum(output) * deadband;
                }

                turretMotor.setPower(-output);
            }

            lastError = error;
            visionTimer.reset();

        } else {
            if (visionTimer.seconds() > 0.2) {
                turretMotor.setPower(0);
            }
        }
    }
}
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class TurretPIDtuner extends OpMode {

    public DcMotorEx turretMotor;
    public Limelight3A limelight;

    // --- TUNABLE PARAMETERS ---
    double Kp = 0.0077;    // Proportional: The "Push"
    double Kd = 0.0008;    // Derivative: The "Brake"
    double deadband = 0.06; // Min power to stop motor "humming"
    double errorTolerance = 1.5; // Ignore errors smaller than 0.5 degrees

    double lastError = 0;
    double derivative = 0;
    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001};
    int stepIndex = 2;
    ElapsedTime timer = new ElapsedTime();

    boolean lastUp, lastDown, lastLeft, lastRight, lastTriangle, lastA, lastB;

    @Override
    public void init() {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");

        // Use RUN_WITHOUT_ENCODER so we have raw power control
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        timer.reset();
    }

    @Override
    public void loop() {
        // --- TUNING CONTROLS ---
        if (gamepad1.triangle && !lastTriangle) stepIndex = (stepIndex + 1) % stepSizes.length;
        if (gamepad1.dpad_up && !lastUp) Kp += stepSizes[stepIndex];
        if (gamepad1.dpad_down && !lastDown) Kp -= stepSizes[stepIndex];
        if (gamepad1.dpad_right && !lastRight) Kd += stepSizes[stepIndex];
        if (gamepad1.dpad_left && !lastLeft) Kd -= stepSizes[stepIndex];
        if (gamepad1.a && !lastA) deadband += 0.005;
        if (gamepad1.b && !lastB) deadband -= 0.005;

        Kp = Range.clip(Kp, 0, 0.02);
        Kd = Range.clip(Kd, 0, 0.005);
        deadband = Range.clip(deadband, 0.01, 0.2);

        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;
        lastTriangle = gamepad1.triangle; lastA = gamepad1.a; lastB = gamepad1.b;

        // --- CUSTOM PID LOGIC ---
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            double error = result.getTx(); // Degrees from Limelight
            double dt = timer.seconds();
            timer.reset();

            if (dt > 0) {
                // Calculate Derivative (Change in error over time)
                if (dt > 0.001) {
                    double rawDerivative = (error - lastError) / dt;
                    derivative = 0.7 * derivative + 0.3 * rawDerivative;
                }

                // 1. Proportional: Power based on error
                // We use a small exponent (1.1) to make the curve gentler near the center
                double pOutput = Math.signum(error) * Math.pow(Math.abs(error), 1.1) * Kp;

                // 2. Derivative: Subtracts power based on how fast we are closing the gap
                double dOutput = derivative * Kd;

                // 3. Safety & Precision Filters
                double output = pOutput + dOutput;

                if (Math.abs(error) < errorTolerance) {
                    turretMotor.setPower(0);
                } else {
                    output = Range.clip(output, -0.7, 0.7);

                    if (Math.abs(output) < deadband) {
                        output = Math.signum(output) * deadband;
                    }

                    turretMotor.setPower(-output);
                }
                lastError = error;
            }
        } else {
            turretMotor.setPower(0);
        }

        // --- TELEMETRY ---
        telemetry.addData("Step Size", stepSizes[stepIndex]);
        telemetry.addLine("-------------------");
        telemetry.addData("Kp (Push)", "%.5f", Kp);
        telemetry.addData("Kd (Brake)", "%.5f", Kd);
        telemetry.addData("Deadband", "%.3f", deadband);
        telemetry.addLine("-------------------");
        telemetry.addData("Limelight tx", "%.2f", lastError);
        telemetry.addData("Encoder Ticks", turretMotor.getCurrentPosition());
        telemetry.update();
    }
}
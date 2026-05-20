package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
@Disabled
@TeleOp
public class FinalTurretBot extends LinearOpMode {

    // --- DRIVETRAIN ---
    DcMotorEx leftFront, leftBack, rightFront, rightBack;

    // --- TURRET ---
    DcMotorEx turretMotor;
    Servo hood;
    Limelight3A limelight;

    double lastError = 0;
    double derivative = 0;
    double predictedError = 0;

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime visionTimer = new ElapsedTime();

    // --- TUNED VALUES ---
    double Kp = 0.0088;
    double Kd = 0.00065;
    double deadband = 0.06;
    double errorTolerance = 1.5;


    IMU imu;

    @Override
    public void runOpMode() {

        // --- DRIVE INIT ---
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // --- TURRET INIT ---
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        hood = hardwareMap.get(Servo.class, "hood");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();

        // --- IMU ---
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));

        timer.reset();

        waitForStart();

        while (opModeIsActive()) {

            // =========================
            // 🚗 FIELD CENTRIC DRIVE
            // =========================
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

            leftFront.setPower((rotY + rotX + rx) / denominator);
            leftBack.setPower((rotY - rotX + rx) / denominator);
            rightFront.setPower((rotY - rotX - rx) / denominator);
            rightBack.setPower((rotY + rotX - rx) / denominator);

            if (gamepad1.options) imu.resetYaw();

            // =========================
            // 🎯 TURRET TRACKING
            // =========================
            updateTurret();

            // =========================
            // 📊 TELEMETRY
            // =========================
            telemetry.addData("Error", lastError);
            telemetry.addData("Derivative", derivative);
            telemetry.update();
        }

        limelight.stop();
    }

    // =========================
    // 🎯 TURRET FUNCTION
    // =========================
    public void updateTurret() {
        LLResult result = limelight.getLatestResult();

        double dt = timer.seconds();
        timer.reset();

        if (result != null && result.isValid()) {
            double error = result.getTx();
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
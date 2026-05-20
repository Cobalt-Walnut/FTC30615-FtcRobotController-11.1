package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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

@TeleOp(name="FieldCentricTurret")
public class FieldCentricTurret extends LinearOpMode {

    // --- HARDWARE ---
    private DcMotorEx leftFront, leftBack, rightFront, rightBack;
    private DcMotorEx turretMotor, launcher, elevate, intake;
    private Servo hood;
    private IMU imu;
    private Limelight3A limelight;

    // --- TURRET PID & SAFETY ---
    private double Kp = 0.005;         // Proportional "Push"
    private double Kd = 0.0006;        // Derivative "Brake"
    private double deadband = 0.1;     // Minimum power to stop humming/clicking
    private double errorTolerance = 2.0; // Degrees of error to ignore
    private double lastError = 0;
    private ElapsedTime timer = new ElapsedTime();

    // --- SHOOTER SETTINGS ---
    private final double TARGET_VELO = 1700;
    private final double VELO_TOLERANCE = 150.0;
    private final double HOMING_VELOCITY_THRESHOLD = 50.0;
    private final double HOMING_POWER = 0.2;

    @Override
    public void runOpMode() throws InterruptedException {
        // 1. Drivetrain Initialization
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // 2. Turret & Attachment Initialization
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        elevate = hardwareMap.get(DcMotorEx.class, "elevate");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        hood = hardwareMap.get(Servo.class, "hood");

        // --- TURRET MODE ---
        // We use RUN_WITHOUT_ENCODER for custom software PID
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        // --- LAUNCHER PIDF ---
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients launcherPIDF = new PIDFCoefficients(28.8, 0, 0, 15.7018);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, launcherPIDF);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 3. Sensor Initialization
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();

        telemetry.addLine("Ready to Start");
        telemetry.update();

        waitForStart();

        // --- HOMING PROCEDURE ---
        // Note: We use raw power for homing, then reset to WITHOUT_ENCODER
        turretMotor.setPower(-HOMING_POWER);
        sleep(250);
        while (opModeIsActive() && Math.abs(turretMotor.getVelocity()) > HOMING_VELOCITY_THRESHOLD) {
            telemetry.addData("Status", "Homing...");
            telemetry.update();
        }
        turretMotor.setPower(0);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        while (opModeIsActive()) {
            // Launcher speed check
            double currentVelo = launcher.getVelocity();
            boolean isReadyToShoot = Math.abs(currentVelo - TARGET_VELO) < VELO_TOLERANCE;

            // --- DRIVE LOGIC ---
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1;
            double rx = gamepad1.right_stick_x;

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            leftFront.setPower((rotY + rotX + rx) / denominator);
            leftBack.setPower((rotY - rotX + rx) / denominator);
            rightFront.setPower((rotY - rotX - rx) / denominator);
            rightBack.setPower((rotY + rotX - rx) / denominator);

            if (gamepad1.options) imu.resetYaw();

            // --- INTAKE/SHOOT LOGIC ---
            if (gamepad1.left_bumper) {
                if (isReadyToShoot) {
                    intake.setPower(-1.0);
                    elevate.setPower(-1.0);
                } else {
                    intake.setPower(-0.7);
                    elevate.setPower(-0.4);
                }
            } else if (gamepad1.square) {
                intake.setPower(1.0);
                elevate.setPower(1.0);
            } else {
                intake.setPower(0);
                elevate.setPower(0);
            }

            launcher.setVelocity(TARGET_VELO);
            hood.setPosition(gamepad1.left_trigger);

            // --- TURRET PID TRACKING ---
            if (!gamepad1.triangle) {
                LLResult result = limelight.getLatestResult();
                if (result != null && result.isValid()) {
                    double error = result.getTx();
                    double dt = timer.seconds();
                    timer.reset();

                    if (dt > 0) {
                        double derivative = (error - lastError) / dt;

                        // 1. Proportional with Exponent
                        double pOutput = Math.signum(error) * Math.pow(Math.abs(error), 1.1) * Kp;
                        // 2. Derivative (Braking)
                        double dOutput = derivative * Kd;

                        double totalOutput = pOutput + dOutput;

                        // 3. Safety Deadband & Tolerance
                        if (Math.abs(error) < errorTolerance || Math.abs(totalOutput) < deadband) {
                            turretMotor.setPower(0);
                        } else {
                            turretMotor.setPower(-(Range.clip(totalOutput, -0.8, 0.8)));
                        }
                        lastError = error;
                    }
                } else {
                    turretMotor.setPower(0);
                }
            } else {
                turretMotor.setPower(0);
                lastError = 0;
            }

            // --- TELEMETRY ---
            telemetry.addData("Shooter Ready", isReadyToShoot);
            telemetry.addData("Target/Current Velo", "%f / %f", TARGET_VELO, currentVelo);
            telemetry.addData("Limelight tx", lastError);
            telemetry.update();
        }
        limelight.stop();
    }
}
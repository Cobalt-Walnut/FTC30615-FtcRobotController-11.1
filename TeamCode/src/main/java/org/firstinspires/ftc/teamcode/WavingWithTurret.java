package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import java.util.List;
import java.util.concurrent.TimeUnit;

@TeleOp

public class WavingWithTurret extends LinearOpMode {
    // Hardware
    private DcMotorEx turretMotor;
    private DcMotorEx launcher;
    private DcMotorEx elevate;
    //private DcMotorEx intake;
    private DcMotorEx wave;
    private int waveTargetB = 500; // The "high" position, goes to it SECOND
    private int waveTargetA = 0; // The "low" position, goes to it FIRST
    private ElapsedTime waveTimer = new ElapsedTime();
    private boolean waveState = false; // Toggle tracker
    private Servo hood;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    // PD Constants (Tune these!)
    double Kp = 0.012;
    double Kd = 0.004;

    //double ks = 0.05; //Boost to turret pid
    double lastError = 0;

    int targetTagId = 20; //20 is BLUE, 24 is RED

    private final double HOMING_VELOCITY_THRESHOLD = 50.0;
    private final double HOMING_POWER = 0.2;
    ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {

        // 1. Initialize Turret Motor
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        elevate = hardwareMap.get(DcMotorEx.class, "elevate");
        //intake = hardwareMap.get(DcMotorEx.class, "intake");

        // Sets up waving controls
        wave = hardwareMap.get(DcMotorEx.class, "wave");
        wave.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        wave.setTargetPosition(0);
        wave.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        wave.setPower(0.5); // Set the speed of the oscillation

        hood = hardwareMap.get(Servo.class, "hood");

        // 2. Camera
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();
        while (!isStopRequested() && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addLine("Waiting for Camera...");
            telemetry.update();
        }
        // 3. Set Camera Gain (FOR LOGI 720P ONLY)

        ExposureControl myExposureControl = visionPortal.getCameraControl(ExposureControl.class);
        GainControl myGainControl = visionPortal.getCameraControl(GainControl.class);

        myExposureControl.setMode(ExposureControl.Mode.Manual);

        myExposureControl.setExposure(5, TimeUnit.MILLISECONDS);
        myGainControl.setGain(200);

        waitForStart();

        // --- HOMING PROCEDURE ---
        // 1. Move towards the hard stop
        turretMotor.setPower(-HOMING_POWER); // Assuming negative moves toward stop

        // 2. Detect the hard stop
        while (opModeIsActive() && Math.abs(turretMotor.getVelocity()) > HOMING_VELOCITY_THRESHOLD) {
            // Wait for velocity to drop
            telemetry.addData("Velocity", turretMotor.getVelocity());
            telemetry.update();
        }

        // 3. Optional: Brief wait to ensure it's firmly against the stop
        sleep(200);

        // 4. Stop the motor
        turretMotor.setPower(0);

        // 5. Reset the encoder position to zero
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // 6. Set mode back to run using encoder for normal operation
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addLine("Turret Homed");
        telemetry.update();

        //Start Init the Hood

        /*
        hood.getPosition();

        while double hood.getPosition() <=
        */


        while (opModeIsActive()) {
            telemetry.addData("Targeted AprilTag", targetTagId);

            hood.setPosition(0.0);

            if (gamepad1.circle) {
                targetTagId = 20; //BLUE
                telemetry.addLine("BLUE");
            } else if (gamepad1.square){
                targetTagId = 24; //RED
                telemetry.addLine("RED");
            }

            launcher.setPower(gamepad1.right_stick_y);
            elevate.setPower(gamepad1.left_stick_y);
            //intake.setPower(gamepad1.left_stick_y);

            //hood.setPosition(gamepad1.right_stick_y);



            List<AprilTagDetection> detections = aprilTag.getDetections();
            AprilTagDetection targetTag = null;

            // Find the first valid tag
            for (AprilTagDetection detection : detections) {
                if (detection.metadata != null) {
                    if (detection.id == targetTagId) {
                        targetTag = detection;
                        break;
                    }
                }
            }

            if (targetTag != null) {
                // The 'bearing' is the horizontal angle to the tag
                double error = targetTag.ftcPose.bearing;
                double dt = timer.seconds();
                timer.reset();

                // PD Calculation
                double derivative = (error - lastError) / dt;
                double pidOutput = (Math.signum(error) * Math.pow(Math.abs(error), 1.2) * Kp) + (derivative * Kd);

                //double finalOutput = pidOutput + (Math.signum(error) * ks);
                if (Math.abs(error) < 2.0) {
                    turretMotor.setPower(0);
                }
                else {
                    turretMotor.setPower((Range.clip(pidOutput, -0.5, 0.5)));
                }
                lastError = error;
            } else {
                turretMotor.setPower(0); // Stop if no tag seen
                timer.reset();
            }

            // OSCILLATION LOGIC - Non-blocking
            if (waveTimer.seconds() > 1.0) { // Change direction every 1 second
                waveState = !waveState; // Flip the toggle

                if (waveState) {
                    wave.setTargetPosition(waveTargetA); // Go to position A
                } else {
                    wave.setTargetPosition(waveTargetB);   // Go to position B
                }

                waveTimer.reset();
            }

            telemetry.addData("KP", Kp);
            telemetry.addData("KD", Kd);
            telemetry.addData("Launch Pwr", gamepad1.right_stick_y);
            telemetry.addData("Elevate/Intake", gamepad1.left_stick_y);
            telemetry.update();
        }
    }
}

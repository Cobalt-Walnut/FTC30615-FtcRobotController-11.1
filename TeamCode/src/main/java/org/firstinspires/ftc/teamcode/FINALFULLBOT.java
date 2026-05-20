package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp
public class FINALFULLBOT extends LinearOpMode {

    private int TARGET_ID = 20;

    // =========================
    // DRIVETRAIN
    // =========================
    DcMotorEx leftFront, leftBack, rightFront, rightBack;

    // =========================
    // SHOOTER + TURRET
    // =========================
    DcMotorEx turretMotor;
    DcMotorEx launcher;
    DcMotorEx elevate;
    DcMotorEx intake;

    Servo hood;
    Servo gate;

    Limelight3A limelight;
    GoBildaPinpointDriver pinpoint;

    // =========================
    // ODOMETRY
    // =========================
    double parallelPodY = -102.19 / 25.4;
    double perpendicularPodX = -45.04 / 25.4;
    double headingOffset = 0;

    // =========================
    // TURRET PID
    // =========================
    double Kp = 0.0068;
    double Kd = 0.00068;
    double deadband = 0.06;
    double errorTolerance = 1.0;
    double cameraOffsetDeg = -2.5;

    double lastError = 0;
    double derivative = 0;
    double predictedError = 0;

    ElapsedTime timer = new ElapsedTime();
    ElapsedTime visionTimer = new ElapsedTime();
    ElapsedTime shootTimer = new ElapsedTime();

    boolean wasReady = false;

    // =========================
    // SHOOTER SETTINGS
    // =========================
    double idleVelo = 1400;
    double shootVelo = 1700;
    double tolerance = 75;

    double computedHood = 0.5;

    double kdLocal = Kd;

    double cameraUpAngle = 22.5;
    double cameraHeight = 33.5;

    double tx = 0;
    double ty = 0;

    // ===== SHORT
    double s2 = 0.000662393;
    double s1 = -0.0905342;
    double s0 = 3.40462;

    // ===== MID
    double m4 = 3.15204 * (Math.pow(10, -9));
    double m3 = -0.00000211078;
    double m2 = 0.000471531;
    double m1 = -0.0424151;
    double m0 = 1.85488;

    // ===== LONG
    double l2 = 0.000250945;
    double l1 = -0.148797;
    double l0 = 22.46136;


    //Other

    double gatePos1 = 0.4; //Close

    double gatePos2 = 0.0; //Open


    @Override
    public void runOpMode() {

        // =========================
        // DRIVE INIT
        // =========================
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // =========================
        // SHOOTER INIT
        // =========================
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        elevate = hardwareMap.get(DcMotorEx.class, "elevate");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        hood = hardwareMap.get(Servo.class, "hood");
        gate = hardwareMap.get(Servo.class, "gate");

        gate.setPosition(0.4);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(28.8, 0, 0, 15.7018)
        );

        // =========================
        // TURRET INIT
        // =========================
        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");

        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // =========================
        // LIMELIGHT
        // =========================
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();

        // =========================
        // ODOMETRY
        // =========================
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(parallelPodY, perpendicularPodX);
        pinpoint.recalibrateIMU();

        Pose2D pose;

        waitForStart();

        pinpoint.resetPosAndIMU();

        pose = pinpoint.getPosition();

        pinpoint.update();

        headingOffset = pose.getHeading(AngleUnit.RADIANS);

        while (opModeIsActive()) {

            // =========================
            // FIELD CENTRIC DRIVE
            // =========================
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            pinpoint.update();

            pose = pinpoint.getPosition();

            double heading =
                    pose.getHeading(AngleUnit.RADIANS) - headingOffset;

            double rotX =
                    x * Math.cos(-heading) - y * Math.sin(-heading);

            double rotY =
                    x * Math.sin(-heading) + y * Math.cos(-heading);

            double denominator =
                    Math.max(Math.abs(rotY)
                            + Math.abs(rotX)
                            + Math.abs(rx), 1);

            leftFront.setPower((rotY + rotX + rx) / denominator);
            leftBack.setPower((rotY - rotX + rx) / denominator);
            rightFront.setPower((rotY - rotX - rx) / denominator);
            rightBack.setPower((rotY + rotX - rx) / denominator);

            if (gamepad1.options) {
                headingOffset =
                        pose.getHeading(AngleUnit.RADIANS);
            }

            // =========================
            // LIMELIGHT
            // =========================
            LLResult result = limelight.getLatestResult();

            double distanceCm = -1;

            boolean targetValid = false;

            if (result != null && result.isValid()) {

                for (LLResultTypes.FiducialResult tag :
                        result.getFiducialResults()) {

                    if (tag.getFiducialId() == TARGET_ID) {

                        tx = tag.getTargetXDegrees();
                        ty = tag.getTargetYDegrees();

                        targetValid = true;
                    }
                }

                double totalAngle;

                totalAngle = Math.toRadians(cameraUpAngle + ty);
                telemetry.addData("total angle", totalAngle);

                distanceCm =
                        (75.0 - cameraHeight) //Height of apriltag - camera height
                                / Math.tan(totalAngle);

                if (distanceCm > 0 && distanceCm < 500) {

                    if (distanceCm < 270) {
                        kdLocal = Kd;
                    } else {
                        kdLocal = Kd - 0.0001;
                    }

                    // =========================
                    // HOOD CALCULATION
                    // =========================
                    if (distanceCm > 200 && distanceCm < 255) {

                        computedHood = 0.6;

                    } else if (distanceCm <= 80) {

                        computedHood =
                                s2 * distanceCm * distanceCm
                                        + s1 * distanceCm
                                        + s0;

                    } else if (distanceCm <= 255) {

                        computedHood =
                                m4 * distanceCm * distanceCm * distanceCm * distanceCm
                                        + m3 * distanceCm * distanceCm * distanceCm
                                        + m2 * distanceCm * distanceCm
                                        + m1 * distanceCm
                                        + m0;

                    } else if (distanceCm >= 280) {

                        computedHood =
                                l2 * distanceCm * distanceCm
                                        + l1 * distanceCm
                                        + l0;
                    }

                    computedHood =
                            Range.clip(computedHood, 0, 1);
                }
            }

            // =========================
            // APPLY HOOD
            // =========================
            hood.setPosition(computedHood);

            // =========================
            // TURRET
            // =========================
            updateTurret(tx, targetValid, kdLocal);

            // =========================
            // SHOOTER STATE
            // =========================

            boolean shooting = gamepad1.right_trigger > 0.5;

            if (gamepad1.right_trigger > 0.1) {

                gate.setPosition(gatePos2);

            } else {

                gate.setPosition(gatePos1);

            }

            double commandedVelo;

            if (shooting) {

                commandedVelo = shootVelo;

                // Distance compensation
                if (distanceCm < 80) {

                    shootVelo = 1400;

                } else if (distanceCm >= 280) {

                    shootVelo = 1900;
                }

            } else {

                commandedVelo = idleVelo;
            }

            // Apply launcher velocity
            launcher.setVelocity(commandedVelo);

            // =========================
            // INTAKE / ELEVATOR
            // =========================

            if (gamepad1.left_trigger_pressed) {

                intake.setPower(-0.7);
                elevate.setPower(-1);

            } else if (gamepad1.left_bumper) {

                // Reverse
                intake.setPower(0.5);
                elevate.setPower(0.8);

            } else {

                intake.setPower(0);
                elevate.setPower(0);
            }

            // =========================
            // RESET SHOOTER RPM
            // =========================

            if (gamepad1.rightTriggerWasPressed()) {
                shootVelo = 1700;
            }
            if (gamepad1.circle) {
                hood.setPosition(0);
            }
            if (gamepad1.triangleWasPressed()) {
                if (TARGET_ID == 20) {
                    TARGET_ID = 24;
                } else {
                    TARGET_ID = 20;
                }
            }

            // =========================
            // TELEMETRY
            // =========================

            double Odox =
                    pose.getX(DistanceUnit.INCH);

            double Odoy =
                    pose.getY(DistanceUnit.INCH);

            double Odoheading =
                    Math.toDegrees(
                            pose.getHeading(
                                    AngleUnit.RADIANS));

            telemetry.addData("Distance", distanceCm);

            telemetry.addData(
                    "Target Velocity",
                    commandedVelo);

            telemetry.addData(
                    "Current Velocity",
                    launcher.getVelocity());

            telemetry.addData(
                    "Shooting",
                    shooting);
            telemetry.addData("Raw Velocity", launcher.getVelocity());
            telemetry.addData("Abs Velocity", Math.abs(launcher.getVelocity()));


            telemetry.addData(
                    "Hood",
                    computedHood);

            telemetry.addData(
                    "tx",
                    lastError);
            telemetry.addData( "ty", ty);
            telemetry.addData("totalAngleDeg",
                    cameraUpAngle + ty);

            telemetry.addData(
                    "Pinpoint X",
                    Odox);

            telemetry.addData(
                    "Pinpoint Y",
                    Odoy);

            telemetry.addData(
                    "Pinpoint Heading (deg)",
                    Odoheading);

            //telemetry.addData("Orintation", "")

            telemetry.update();
        }

        limelight.stop();
    }

    public void updateTurret(
            double tx,
            boolean targetValid,
            double kdLocal) {

        double dt = timer.seconds();

        timer.reset();

        if (targetValid) {

            double error = tx - cameraOffsetDeg;

            predictedError =
                    error + derivative * 0.12;

            if (dt > 0.001) {

                double rawDerivative =
                        (error - lastError) / dt;

                derivative =
                        0.7 * derivative
                                + 0.3 * rawDerivative;
            }

            double pOutput =
                    Math.signum(predictedError)
                            * Math.pow(
                            Math.abs(predictedError),
                            1.1)
                            * Kp;

            double dOutput =
                    derivative
                            * (kdLocal
                            / (1 + Math.abs(error)));

            double output =
                    pOutput + dOutput;

            if (Math.abs(error)
                    < errorTolerance) {

                turretMotor.setPower(0);

            } else if (Math.abs(error) > 7) {

                output =
                        Range.clip(
                                output,
                                -0.3,
                                0.3);

                if (Math.abs(output)
                        < deadband) {

                    output =
                            Math.signum(output)
                                    * deadband;
                }

                turretMotor.setPower(-output);

            } else {

                output =
                        Range.clip(
                                output,
                                -0.85,
                                0.85);

                if (Math.abs(output)
                        < deadband) {

                    output =
                            Math.signum(output)
                                    * deadband;
                }

                turretMotor.setPower(-output);
            }

            lastError = error;

            visionTimer.reset();

        } else if (visionTimer.seconds() > 0.2) {

            turretMotor.setPower(0);
        }
    }
}
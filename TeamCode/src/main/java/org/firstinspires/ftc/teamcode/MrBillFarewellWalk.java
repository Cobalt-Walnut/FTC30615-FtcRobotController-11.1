package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class MrBillFarewellWalk extends LinearOpMode {

    DcMotorEx turretMotor, intake;
    Servo hood;
    Limelight3A limelight;

    enum State { HOMING, CENTERING, SCANNING, TRACKING }
    State currentState = State.HOMING;

    // --- CONSTANTS ---
    final double HOMING_POWER = 0.2;

    final double STALL_VELOCITY_THRESHOLD = 5;
    final double STALL_TIME = 0.2;

    final double CENTER_OFFSET_TICKS = -70;
    final double TICKS_45 = 51.5;

    final double MAX_TURRET_POWER = 0.2;
    final double MIN_TURRET_POWER = 0.18;

    final double HOOD_SPEED = 0.2;
    final double INTAKE_POWER = -0.3;

    double currentTurretPower = 0;
    double maxAccel = 0.03;  // LOWER = smoother, HIGHER = snappier

    // --- STATE VARS ---
    boolean goingPositive = true;
    boolean hasMoved = false;

    double hoodPos = 0;
    boolean hoodIncreasing = true;
    boolean intakeOn = true;

    // --- TIMERS ---
    ElapsedTime stallTimer = new ElapsedTime();
    ElapsedTime intakeTimer = new ElapsedTime();
    ElapsedTime loopTimer = new ElapsedTime();

    // --- TRACKING ---
    double lastError = 0;
    double derivative = 0;
    double Kp = 0.0088;
    double Kd = 0.00065;

    @Override
    public void runOpMode() {

        turretMotor = hardwareMap.get(DcMotorEx.class, "turrent");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        hood = hardwareMap.get(Servo.class, "hood");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        limelight.start();

        waitForStart();

        loopTimer.reset();
        intakeTimer.reset();

        while (opModeIsActive()) {

            double dt = loopTimer.seconds();
            loopTimer.reset();

            updateIntake();
            updateHood(dt);

            switch (currentState) {
                case HOMING:
                    doHoming();
                    break;

                case CENTERING:
                    doCentering();
                    break;

                case SCANNING:
                    doScanning();
                    checkForTag();
                    break;

                case TRACKING:
                    doTracking();
                    break;
            }

            telemetry.addData("State", currentState);
            telemetry.addData("Pos", turretMotor.getCurrentPosition());
            telemetry.addData("Vel", turretMotor.getVelocity());
            telemetry.update();
        }

        limelight.stop();
    }

    // =========================
    // 🧭 HOMING (FIXED)
    // =========================
    void doHoming() {

        setTurretPowerSmooth(HOMING_POWER);

        double vel = Math.abs(turretMotor.getVelocity());

        // detect if we've actually moved
        if (vel > 20) {
            hasMoved = true;
        }

        // only allow stall detection AFTER movement
        if (hasMoved && vel < STALL_VELOCITY_THRESHOLD) {
            if (stallTimer.seconds() > STALL_TIME) {

                setTurretPowerSmooth(0);

                turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                hasMoved = false;
                currentState = State.CENTERING;
            }
        } else {
            stallTimer.reset();
        }
    }

    void setTurretPowerSmooth(double targetPower) {

        double delta = targetPower - currentTurretPower;

        // limit how fast power can change
        delta = Range.clip(delta, -maxAccel, maxAccel);

        currentTurretPower += delta;

        turretMotor.setPower(currentTurretPower);
    }

    void doCentering() {
        double current = turretMotor.getCurrentPosition();
        double error = CENTER_OFFSET_TICKS - current;
        double distance = Math.abs(error);

        double power = 0.25 * Math.signum(error); // simple, strong move

        setTurretPowerSmooth(power);

        if (distance < 3) {
            turretMotor.setPower(0);
            currentState = State.SCANNING;
        }
    }

    // =========================
    // 🔁 SCANNING (FIXED)
    // =========================
    void doScanning() {

        double current = turretMotor.getCurrentPosition();

        double center = CENTER_OFFSET_TICKS;
        double target = goingPositive ? center + TICKS_45 : center - TICKS_45;

        double error = target - current;
        double distance = Math.abs(error);

        double power = (distance / TICKS_45) * MAX_TURRET_POWER;

        // enforce usable power only when not super close
        if (distance > 5 && power < MIN_TURRET_POWER) {
            power = MIN_TURRET_POWER;
        }

        power = Range.clip(power, -MAX_TURRET_POWER, MAX_TURRET_POWER);
        power *= Math.signum(error);

        // KICKSTART if stuck
        if (Math.abs(turretMotor.getVelocity()) < 2 && distance > 10) {
            power = 0.25 * Math.signum(error);
        }

        setTurretPowerSmooth(power);

        if (distance < 3) {
            goingPositive = !goingPositive;
        }
    }

    // =========================
    // 👁️ TRACKING
    // =========================
    void doTracking() {
        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            currentState = State.SCANNING;
            return;
        }

        double error = result.getTx();

        double rawDerivative = (error - lastError) / 0.02;
        derivative = 0.7 * derivative + 0.3 * rawDerivative;

        double output = (error * Kp) + (derivative * Kd);
        output = Range.clip(output, -0.5, 0.5);

        setTurretPowerSmooth(-output);


        // REAL stall detection
        if (Math.abs(output) > 0.25 &&
                Math.abs(turretMotor.getVelocity()) < STALL_VELOCITY_THRESHOLD) {

            if (stallTimer.seconds() > STALL_TIME) {
                currentState = State.SCANNING;
            }
        } else {
            stallTimer.reset();
        }

        lastError = error;
    }

    void checkForTag() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            currentState = State.TRACKING;
        }
    }

    // =========================
    // 🎛️ HOOD
    // =========================
    void updateHood(double dt) {
        if (hoodIncreasing) {
            hoodPos += HOOD_SPEED * dt;
            if (hoodPos >= 0.6) {
                hoodPos = 0.6;
                hoodIncreasing = false;
            }
        } else {
            hoodPos -= HOOD_SPEED * dt;
            if (hoodPos <= 0) {
                hoodPos = 0;
                hoodIncreasing = true;
            }
        }
        hood.setPosition(hoodPos);
    }

    // =========================
    // 🔄 INTAKE
    // =========================
    void updateIntake() {
        if (intakeTimer.seconds() > 2.0) {
            intakeOn = !intakeOn;
            intakeTimer.reset();
        }
        intake.setPower(intakeOn ? INTAKE_POWER : 0);
    }
}
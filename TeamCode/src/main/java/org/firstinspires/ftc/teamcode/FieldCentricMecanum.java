package org.firstinspires.ftc.teamcode;

// Base OpMode and TeleOp registration
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Hardware classes for the drivetrain
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// New Universal IMU (Gyro) classes
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

// Navigation and Angle units
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


//Hi
@TeleOp

public class FieldCentricMecanum extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize motors using your specific names
        DcMotor leftFront = hardwareMap.dcMotor.get("leftFront");
        DcMotor leftBack = hardwareMap.dcMotor.get("leftBack");
        DcMotor rightFront = hardwareMap.dcMotor.get("rightFront");
        DcMotor rightBack = hardwareMap.dcMotor.get("rightBack");

        // Reverse left side motors so they move forward with positive power
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // Retrieve and initialize the IMU (Internal Gyro)
        IMU imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y; // Remember, Y stick is reversed!
            double x = gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
            double rx = gamepad1.right_stick_x;

            // Get robot heading in radians
            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Rotate the movement vector by the robot's heading
            // This is the "Field-Oriented" math
            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

            // Denominator is the largest motor power or 1
            // This keeps the power ratios correct
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            //Motor Outputs

            leftFront.setPower(frontLeftPower);
            leftBack.setPower(backLeftPower);
            rightFront.setPower(frontRightPower);
            rightBack.setPower(backRightPower);

            //Telementary

            telemetry.addLine("Motor Varibles:" + "/n");

            telemetry.addData("Left Stick Y", gamepad1.left_stick_y);
            telemetry.addData("Right Stick X", gamepad1.left_stick_x);
            telemetry.addData("Yaw Angle", botHeading);
            telemetry.addLine("");

            telemetry.addLine("Varible Vectors:" + "/n");
            telemetry.addData("Rotation X", rotX);
            telemetry.addData("Rotation Y", rotY);
            telemetry.addLine("");

            telemetry.addLine("Motor Values:" + "/n");
            telemetry.addData("Motor ", rotX);
            telemetry.addData("Rotation Y", rotY);
            telemetry.addData("Rotation X", rotX);
            telemetry.addData("Rotation Y", rotY);
            telemetry.addLine("");


            // Optional: reset gyro if the heading drifts
            if (gamepad1.options) {
                imu.resetYaw();
            }
        }
    }
}


package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
@TeleOp
@Disabled
public class IanTest extends OpMode {
    //Variables here I think

    private DcMotor intake_motor;
    private DcMotor intake_motor2;
    @Override

    public void init() {
        //Initialize
        intake_motor = hardwareMap.get(DcMotor.class, "leftBack");
        intake_motor2 = hardwareMap.get(DcMotor.class, "rightFront");
    }

    public void loop() {
        //Loop
        double power = -gamepad1.right_stick_y;
        intake_motor.setPower(power);
        intake_motor2.setPower(power);
    }
}

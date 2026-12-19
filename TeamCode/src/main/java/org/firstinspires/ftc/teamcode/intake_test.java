package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Disabled
@TeleOp(name = "intake test", group = "OpMode")
public class intake_test extends OpMode {
    public DcMotor intake;
    public DcMotor transfer;
    public DcMotor shooter;

    @Override
    public void init(){
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        shooter = hardwareMap.get(DcMotor.class,"shooter");


    }

    @Override
    public void loop(){
        if (gamepad1.left_trigger > 0.05){
            intake.setPower(-1.0);
        } else if (gamepad1.right_trigger > 0.05){
            intake.setPower(1.0);
        } else{
            intake.setPower(0.0);
        }
    }
}

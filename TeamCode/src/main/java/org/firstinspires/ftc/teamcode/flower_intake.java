package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Disabled
@TeleOp (name="Flower Intake", group = "OpMode")
public class flower_intake extends OpMode {
    private Servo flower;

    @Override
    public void init(){
        flower = hardwareMap.get(Servo.class, "flower");

        flower.setDirection(Servo.Direction.FORWARD);
        flower.setPosition(0.45);

    }

    @Override
    public void loop(){
        if(gamepad1.a){
            flower.setPosition(0.47);

        } else{
            flower.setPosition(flower.getPosition());
        }

        if (gamepad1.b){
            flower.setPosition(0.05);
        }else {
            flower.setPosition(flower.getPosition());
        }

        telemetry.addData("turret1 position", flower.getPosition());
        telemetry.update();
    }
}

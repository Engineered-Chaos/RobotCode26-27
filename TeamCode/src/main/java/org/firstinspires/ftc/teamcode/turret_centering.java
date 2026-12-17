package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Disabled
@TeleOp (name="Turret Centering", group = "OpMode")
public class turret_centering extends OpMode {
    private Servo turret1;
    private Servo turret2;

    @Override
    public void init(){
        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(Servo.Direction.FORWARD);
        turret1.setPosition(0.5);
        turret2.setPosition(0.5);

    }

    @Override
    public void loop(){
        if(gamepad1.a){
            turret1.setPosition(0.2);
            turret2.setPosition(0.2);
        } else{
            turret1.setPosition(turret1.getPosition());
            turret2.setPosition(turret2.getPosition());

        }

        if (gamepad1.b){
            turret1.setPosition(0.8);
            turret2.setPosition(0.8);
        }else{
            turret1.setPosition(turret1.getPosition());
            turret2.setPosition(turret2.getPosition());
        }

        telemetry.addData("turret1 position", turret1.getPosition());
        telemetry.addData("turret2 position", turret2.getPosition());
        telemetry.update();
    }
}

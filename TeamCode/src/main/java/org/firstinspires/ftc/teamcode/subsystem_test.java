package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@Disabled
@TeleOp(name = "Subsystems", group = "OpMode")
public class subsystem_test extends OpMode {

    DcMotor shooter;
    DcMotor intake;
    DcMotor transfer;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
    }

    @Override
    public void loop() {

        shooter.setPower(-0.55);
        // Intake only
        if (gamepad1.right_trigger > 0.05) {
            intake.setPower(1.0);
            transfer.setPower(0.0);
        }
        // Intake + transfer together
        else if (gamepad1.left_trigger > 0.05) {
            intake.setPower(1.0);
            transfer.setPower(0.6);
        }
        // Neither trigger pressed
        else {
            intake.setPower(0.0);
            transfer.setPower(0.0);
        }

        // Shooter independent of intake/transfer

        telemetry.addData("right_trigger", gamepad1.right_trigger);
        telemetry.addData("left_trigger", gamepad1.left_trigger);
        telemetry.addData("intake power", intake.getPower());
        telemetry.addData("transfer power", transfer.getPower());
        telemetry.addData("shooter power", shooter.getPower());
        telemetry.update();
    }
}
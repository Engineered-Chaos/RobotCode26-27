package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "shooter tuning", group = "OpMode")
public class PIDF_tuning extends OpMode {

    public double highVelocity = 1050;

    public double lowVelocity = 500;

    double curTargetVelocity = highVelocity;

    public DcMotorEx shooter;

    public DcMotor transfer;

    public DcMotor intake;

    public Limelight3A limelight;

    double F = 0;

    double P = 0;
    double D = 0;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001};

    int stepIndex = 1;

    @Override
    public void init(){
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        intake = hardwareMap.get(DcMotor.class, "intake");

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        limelight.start();
        telemetry.addLine("Init Complete");

    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            if (curTargetVelocity == highVelocity) {
                curTargetVelocity = lowVelocity;
            } else {
                curTargetVelocity = highVelocity;
            }
        }

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.xWasPressed()) {
            D += stepSizes[stepIndex];
        }
        if (gamepad1.yWasPressed()) {
            D -= stepSizes[stepIndex];
        }


        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        if (gamepad1.left_trigger > 0.05) {
            intake.setPower(1.0);

        }else{
            intake.setPower(0);
        }

        if(gamepad1.right_trigger > 0.05){
            transfer.setPower(1);
        }else{
            transfer.setPower(0);
        }
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, D, F);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        shooter.setVelocity(curTargetVelocity);


        double curVelocity = shooter.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("-------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Tuning D", "%.4f (X/Y)", D);
        
        telemetry.addData("Step Size", "%.4f (B Button", stepSizes[stepIndex]);
        limelight.stop();

    }
}

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Disabled
@TeleOp(name = "shooter")
public class shooter extends LinearOpMode {

    // ---- Tune these ----
    static final double kP = 0.02;        // power per degree of error
    static final double kD = 0.001;       // damping
    static final double kS = 0.05;        // min power to overcome friction
    static final double DEADBAND = 0.7;   // degrees; stop jittering when close enough
    static final double MAX_POWER = 0.6;
    static final int TARGET_TAG_ID = 20;  // use your target tag's ID (or -1 for any)

    @Override
    public void runOpMode() {
        CRServo turretL = hardwareMap.get(CRServo.class, "turret1");
        CRServo turretR = hardwareMap.get(CRServo.class, "turret2");
//        turretR.setDirection(DcMotorSimple.Direction.REVERSE); // flip if they fight each other

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();

        ElapsedTime timer = new ElapsedTime();
        double lastError = 0;
        double lastTime = 0;

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            double power = 0;
            LLResult result = limelight.getLatestResult();

            if (gamepad1.a && result != null && result.isValid()) {  // hold A to auto-aim
                Double tx = result.getTx();

                if (tx != null) {
                    double error = tx;
                    double now = timer.seconds();
                    double dt = Math.max(now - lastTime, 1e-3);
                    double derivative = (error - lastError) / dt;

                    if (Math.abs(error) > DEADBAND) {
                        power = kP * error + kD * derivative;
                        power += Math.signum(error) * kS;   // static friction compensation
                    }
                    lastError = error;
                    lastTime = now;
                }
            } else {
                // manual control when not auto-aiming
                power = -gamepad1.right_stick_x * 0.5;
            }

            power = Range.clip(power, -MAX_POWER, MAX_POWER);
            turretL.setPower(power);
            turretR.setPower(power);

            telemetry.addData("power", power);
            telemetry.addData("valid", result != null && result.isValid());
            telemetry.update();
        }
        limelight.stop();
    }
}
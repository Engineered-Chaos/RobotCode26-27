package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

import java.util.List;

@Disabled
@TeleOp(name = "Turret Tracking")
public class turret_tracking extends LinearOpMode {

    @Override
    public void runOpMode() {

        Limelight3A limelight =
                hardwareMap.get(Limelight3A.class, "limelight");

        CRServo turret1 =
                hardwareMap.get(CRServo.class, "turret1");

        CRServo turret2 =
                hardwareMap.get(CRServo.class, "turret2");

        boolean locked = false;

        double filteredTx = 0;
        double lastPower = 0;

        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {

                List<LLResultTypes.FiducialResult> tags =
                        result.getFiducialResults();

                if (!tags.isEmpty()) {

                    int closestTag =
                            (int) tags.get(0).getFiducialId();

                    double tx = result.getTx();

                    // Aim at hive center rather than the tag
                    double targetTx = tx;

                    if (closestTag == 35) {
                        targetTx = tx + 8.0;
                    }
                    else if (closestTag == 36) {
                        targetTx = tx - 8.0;
                    }
                    else if (closestTag == 31) {
                        targetTx = tx + 8.0;
                    }
                    else if (closestTag == 32) {
                        targetTx = tx - 8.0;
                    }

                    // Heavy smoothing
                    filteredTx =
                            (filteredTx * 0.95) +
                                    (targetTx * 0.05);

                    double power = 0;

                    // -------------------
                    // LOCK / HYSTERESIS
                    // -------------------

                    if (locked) {

                        power = 0;

                        // Don't wake up unless we're REALLY off target
                        if (Math.abs(filteredTx) > 12.0) {
                            locked = false;
                        }
                    }
                    else {

                        // Lock once we're close enough
                        if (Math.abs(filteredTx) < 3.0) {

                            locked = true;
                            power = 0;
                        }

                        // Large correction
                        else if (Math.abs(filteredTx) > 20.0) {

                            power = -0.25 *
                                    Math.signum(filteredTx);
                        }

                        // Medium correction
                        else if (Math.abs(filteredTx) > 10.0) {

                            power = -0.15 *
                                    Math.signum(filteredTx);
                        }

                        // Small correction
                        else {

                            power = -0.05 *
                                    Math.signum(filteredTx);
                        }
                    }

                    // Prevent instant reversals
                    if (Math.signum(power) != Math.signum(lastPower)
                            && Math.abs(lastPower) > 0.01
                            && Math.abs(power) > 0.01) {
                        power = 0;
                    }

                    lastPower = power;

                    turret1.setPower(power);
                    turret2.setPower(power);

                    telemetry.addData("Closest Tag", closestTag);
                    telemetry.addData("Raw tx", tx);
                    telemetry.addData("Target tx", targetTx);
                    telemetry.addData("Filtered tx", filteredTx);
                    telemetry.addData("Locked", locked);
                    telemetry.addData("Power", power);

                } else {

                    turret1.setPower(0);
                    turret2.setPower(0);

                    locked = false;

                    telemetry.addLine("No Tags Found");
                }

            } else {

                turret1.setPower(0);
                turret2.setPower(0);

                locked = false;

                telemetry.addLine("No Valid Result");
            }

            telemetry.update();
        }

        turret1.setPower(0);
        turret2.setPower(0);

        limelight.stop();
    }
}
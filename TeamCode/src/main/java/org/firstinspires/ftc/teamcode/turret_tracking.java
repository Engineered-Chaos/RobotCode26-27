package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

@TeleOp(name = "Red Turret Tracking")
public class turret_tracking extends LinearOpMode {

    private static final int[] GOAL_A_TAGS = {35, 36};
    private static final int[] GOAL_B_TAGS = {31, 32};

    // Set true to allow ANY AprilTag ID if your test tag isn't 31, 32, 35, or 36 yet
    private static final boolean ALLOW_ANY_TAG_FOR_TESTING = false;

    // Set true to require holding Left Bumper; false keeps tracking active during testing
    private static final boolean REQUIRE_LEFT_BUMPER = false;

    // Anti-oscillation tuning
    private static final double MOVE_POWER = 0.30;      // Max drive power when far from center
    private static final double FINE_POWER = 0.14;      // Gentler power inside slow zone to prevent overshoot
    private static final double SLOW_ZONE_DEG = 8.0;    // Start slowing down within this many degrees of 0
    private static final double TX_DEADBAND = 2.00;     // Stop when |tx| is within 2.0 degrees of 0

    // Flip to -1.0 if positive power turns left instead of right
    private static final double TURN_SIGN = -1.0;

    // Set true if servo2 is mounted opposite to servo1
    private static final boolean SERVO_2_OPPOSITE_DIR = false;

    private static class TargetSelection {
        final String goalName;
        final LLResultTypes.FiducialResult closestTag;
        final double distance;

        TargetSelection(String goalName, LLResultTypes.FiducialResult closestTag, double distance) {
            this.goalName = goalName;
            this.closestTag = closestTag;
            this.distance = distance;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        CRServo servo1 = hardwareMap.get(CRServo.class, "turret1");
        CRServo servo2 = hardwareMap.get(CRServo.class, "turret2");

        if (SERVO_2_OPPOSITE_DIR) {
            servo2.setDirection(CRServo.Direction.REVERSE);
        }

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        stopServos(servo1, servo2);

        waitForStart();

        while (opModeIsActive()) {
            boolean trackingEnabled = !REQUIRE_LEFT_BUMPER || gamepad1.left_bumper;

            LLResult result = limelight.getLatestResult();
            TargetSelection selection = selectClosestRedGoal(result);

            // 0.0 = no movement when no tag is seen or tracking is disabled
            double power = 0.0;

            if (trackingEnabled && selection != null) {
                double tx = selection.closestTag.getTargetXDegrees();
                double absTx = Math.abs(tx);

                if (absTx > TX_DEADBAND) {
                    // Use FINE_POWER near target so momentum doesn't shoot past TX_DEADBAND
                    double activePower = (absTx <= SLOW_ZONE_DEG) ? FINE_POWER : MOVE_POWER;
                    double dir = (tx < 0) ? -1.0 : 1.0;
                    power = TURN_SIGN * dir * activePower;
                } else {
                    power = 0.0;
                }

                telemetry.addData("Closest Goal", selection.goalName);
                telemetry.addData("Closest Tag ID", selection.closestTag.getFiducialId());
                telemetry.addData("tx (deg)", "%.2f", tx);
                telemetry.addData("Distance", "%.3f", selection.distance);
            } else {
                telemetry.addData("Tag Status", "No matching tag found");
            }

            servo1.setPower(power);
            servo2.setPower(power);

            addDiagnostics(result, trackingEnabled, power);
            telemetry.update();
        }

        stopServos(servo1, servo2);
        limelight.stop();
    }

    private void addDiagnostics(LLResult result, boolean trackingEnabled, double power) {
        telemetry.addData("Tracking Enabled", trackingEnabled);
        telemetry.addData("Servo Power", "%.2f", power);

        if (result == null) {
            telemetry.addData("LLResult", "null");
            return;
        }

        telemetry.addData("LL isValid()", result.isValid());
        telemetry.addData("Pipeline Index", result.getPipelineIndex());

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            telemetry.addData("Raw Tags Seen", "none");
            return;
        }

        StringBuilder ids = new StringBuilder();
        for (int i = 0; i < fiducials.size(); i++) {
            if (i > 0) ids.append(", ");
            ids.append(fiducials.get(i).getFiducialId());
        }
        telemetry.addData("Raw Tags Seen", ids.toString());
    }

    private void stopServos(CRServo servo1, CRServo servo2) {
        servo1.setPower(0.0);
        servo2.setPower(0.0);
    }

    private TargetSelection selectClosestRedGoal(LLResult result) {
        if (result == null) {
            return null;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            return null;
        }

        TargetSelection best = null;

        for (LLResultTypes.FiducialResult tag : fiducials) {
            int id = tag.getFiducialId();
            String goalName;

            if (containsId(GOAL_A_TAGS, id)) {
                goalName = "Goal A (35/36)";
            } else if (containsId(GOAL_B_TAGS, id)) {
                goalName = "Goal B (31/32)";
            } else if (ALLOW_ANY_TAG_FOR_TESTING) {
                goalName = "Test Tag " + id;
            } else {
                continue;
            }

            double dist = estimateDistance(tag);
            if (best == null || dist < best.distance) {
                best = new TargetSelection(goalName, tag, dist);
            }
        }

        return best;
    }

    private double estimateDistance(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose != null && pose.getPosition() != null) {
            Position p = pose.getPosition();
            return Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        }
        double area = Math.max(tag.getTargetArea(), 1e-6);
        return 100.0 / area;
    }

    private boolean containsId(int[] list, int targetId) {
        for (int id : list) {
            if (id == targetId) {
                return true;
            }
        }
        return false;
    }
}
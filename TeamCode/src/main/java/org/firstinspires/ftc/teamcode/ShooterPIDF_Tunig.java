package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import java.util.List;

@Disabled
@TeleOp(name = "shooter tuning", group = "OpMode")
public class ShooterPIDF_Tunig extends OpMode {
    // =====================================
    // HARDWARE
    // =====================================
    public DcMotorEx shooter;
    public DcMotor transfer;
    public DcMotor intake;
    public CRServo turret1;
    public CRServo turret2;
    public Limelight3A limelight;
    // =====================================
    // SHOOTER SETTINGS
    // =====================================
    public double highVelocity = 1050;
    public double lowVelocity = 500;
    double curTargetVelocity = highVelocity;
    double P = 0.9;
    double I = 0;
    double D = 0;
    double F = 17.77;
    double[] stepSizes = {
            10.0, 1.0, 0.1, 0.01, 0.001
    };
    int stepIndex = 1;
    // =====================================
    // DISTANCE CALIBRATION
    // =====================================
    // Manually measured distance in inches
    double testDistance = 36;
    // Three calibration measurements
    double[] distances = new double[3];
    double[] velocities = new double[3];
    int savedPoints = 0;
    // Quadratic coefficients
    double a = 0;
    double b = 0;
    double c = 0;
    boolean equationReady = false;
    boolean autoVelocity = false;
    // =====================================
    // TURRET TRACKING
    // =====================================
    double filteredTx = 0;
    double lastTurretPower = 0;
    boolean filterInitialized = false;
    // =====================================
    // BUTTON EDGE DETECTION
    // =====================================
    boolean lastA = false;
    boolean lastB = false;
    boolean lastX = false;
    boolean lastY = false;
    boolean lastUp = false;
    boolean lastDown = false;
    boolean lastLeft = false;
    boolean lastRight = false;
    boolean lastLB = false;
    boolean lastRB = false;
    boolean lastStart = false;
    boolean lastBack = false;
    // =====================================
    // INITIALIZATION
    // =====================================
    @Override
    public void init() {
        limelight = hardwareMap.get(
                Limelight3A.class, "limelight"
        );
        shooter = hardwareMap.get(
                DcMotorEx.class, "shooter"
        );
        transfer = hardwareMap.get(
                DcMotor.class, "transfer"
        );
        intake = hardwareMap.get(
                DcMotor.class, "intake"
        );
        turret1 = hardwareMap.get(
                CRServo.class, "turret1"
        );
        turret2 = hardwareMap.get(
                CRServo.class, "turret2"
        );
        shooter.setDirection(
                DcMotor.Direction.REVERSE
        );
        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );
        turret1.setPower(0);
        turret2.setPower(0);
        transfer.setPower(0);
        intake.setPower(0);
        limelight.pipelineSwitch(0);
        limelight.start();
        telemetry.addLine("Shooter Calibration Ready");
        telemetry.update();
    }
    // =====================================
    // MAIN LOOP
    // =====================================
    @Override
    public void loop() {
        double step = stepSizes[stepIndex];
        // =====================================
        // PIDF CONTROLS
        // =====================================
        if (gamepad1.b && !lastB) {
            stepIndex =
                    (stepIndex + 1) % stepSizes.length;
        }
        if (gamepad1.dpad_up && !lastUp) {
            P += step;
        }
        if (gamepad1.dpad_down && !lastDown) {
            P = Math.max(0, P - step);
        }
        if (gamepad1.dpad_right && !lastRight) {
            F += step;
        }
        if (gamepad1.dpad_left && !lastLeft) {
            F = Math.max(0, F - step);
        }
        // =====================================
        // SHOOTER VELOCITY CONTROLS
        // =====================================
        // Left bumper: decrease velocity
        if (gamepad1.left_bumper && !lastLB) {
            if (!autoVelocity) {
                curTargetVelocity =
                        Math.max(0, curTargetVelocity - 25);
            }
        }
        // Right bumper: increase velocity
        if (gamepad1.right_bumper && !lastRB) {
            if (!autoVelocity) {
                curTargetVelocity += 25;
            }
        }
        // =====================================
        // DISTANCE CONTROLS
        // =====================================
        // X: decrease test distance
        if (gamepad1.x && !lastX) {
            testDistance =
                    Math.max(0, testDistance - 6);
        }
        // Y: increase test distance
        if (gamepad1.y && !lastY) {
            testDistance += 6;
        }
        // =====================================
        // SAVE SUCCESSFUL SHOT
        // =====================================
        // A: Save current distance and velocity
        if (gamepad1.a && !lastA) {
            if (!autoVelocity && savedPoints < 3) {
                distances[savedPoints] = testDistance;
                velocities[savedPoints] =
                        curTargetVelocity;
                savedPoints++;
                if (savedPoints == 3) {
                    calculateQuadratic();
                }
            }
        }
        // START: Toggle automatic velocity
        if (gamepad1.start && !lastStart) {
            if (equationReady) {
                autoVelocity = !autoVelocity;
            }
        }
        // BACK: Reset calibration
        if (gamepad1.back && !lastBack) {
            savedPoints = 0;
            equationReady = false;
            autoVelocity = false;
            a = 0;
            b = 0;
            c = 0;
        }
        // =====================================
        // AUTOMATIC VELOCITY
        // =====================================
        if (autoVelocity && equationReady) {
            curTargetVelocity =
                    a * testDistance * testDistance
                            + b * testDistance
                            + c;
            curTargetVelocity =
                    Math.max(0, curTargetVelocity);
        }
        // =====================================
        // APPLY PIDF
        // =====================================
        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, I, D, F)
        );
        shooter.setVelocity(curTargetVelocity);
        // =====================================
        // INTAKE AND TRANSFER
        // =====================================
        if (gamepad1.left_trigger > 0.05) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0);
        }
        if (gamepad1.right_trigger > 0.05) {
            transfer.setPower(1.0);
        } else {
            transfer.setPower(0);
        }
        // =====================================
        // LIMELIGHT TURRET TRACKING
        // =====================================
        LLResult result = limelight.getLatestResult();
        int tagId = -1;
        double rawTx = 0;
        double targetTx = 0;
        double turretPower = 0;
        boolean tagVisible = false;
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> tags =
                    result.getFiducialResults();
            if (tags != null && !tags.isEmpty()) {
                LLResultTypes.FiducialResult tag =
                        tags.get(0);
                tagId = (int) tag.getFiducialId();
                rawTx = result.getTx();
                targetTx = rawTx;
                // Existing hive-center offsets
                if (tagId == 35 || tagId == 31) {
                    targetTx += 8.0;
                }
                else if (tagId == 36 || tagId == 32) {
                    targetTx -= 8.0;
                }
                tagVisible = true;
                // Initialize filter when target appears
                if (!filterInitialized) {
                    filteredTx = targetTx;
                    filterInitialized = true;
                } else {
                    filteredTx =
                            filteredTx * 0.95
                                    + targetTx * 0.05;
                }
                // Continuous turret tracking
                if (Math.abs(filteredTx) < 2.0) {
                    turretPower = 0;
                }
                else if (Math.abs(filteredTx) > 20.0) {
                    turretPower =
                            -0.25 * Math.signum(filteredTx);
                }
                else if (Math.abs(filteredTx) > 10.0) {
                    turretPower =
                            -0.15 * Math.signum(filteredTx);
                }
                else {
                    turretPower =
                            -0.05 * Math.signum(filteredTx);
                }
                // Prevent instant direction reversal
                if (Math.signum(turretPower)
                        != Math.signum(lastTurretPower)
                        && Math.abs(lastTurretPower) > 0.01
                        && Math.abs(turretPower) > 0.01) {
                    turretPower = 0;
                }
            }
        }
        if (!tagVisible) {
            turretPower = 0;
            filterInitialized = false;
        }
        turret1.setPower(turretPower);
        turret2.setPower(turretPower);
        lastTurretPower = turretPower;
        // =====================================
        // SHOOTER TELEMETRY
        // =====================================
        double currentVelocity =
                shooter.getVelocity();
        double error =
                curTargetVelocity - currentVelocity;
        telemetry.addLine("===== SHOOTER =====");
        telemetry.addData(
                "Target Velocity",
                "%.1f", curTargetVelocity
        );
        telemetry.addData(
                "Actual Velocity",
                "%.1f", currentVelocity
        );
        telemetry.addData(
                "Velocity Error",
                "%.1f", error
        );
        telemetry.addData("P", "%.4f", P);
        telemetry.addData("I", "%.4f", I);
        telemetry.addData("D", "%.4f", D);
        telemetry.addData("F", "%.4f", F);
        telemetry.addData(
                "PIDF Step",
                "%.4f", step
        );
        telemetry.addLine("===== TURRET =====");
        telemetry.addData("Tag ID", tagId);
        telemetry.addData("Raw tx", "%.2f", rawTx);
        telemetry.addData("Target tx", "%.2f", targetTx);
        telemetry.addData("Filtered tx", "%.2f", filteredTx);
        telemetry.addData("Turret Power", "%.2f", turretPower);
        telemetry.addData("Tag Visible", tagVisible);
        telemetry.addLine("===== CALIBRATION =====");
        telemetry.addData(
                "Test Distance (in)",
                "%.1f", testDistance
        );
        telemetry.addData(
                "Saved Points",
                "%d / 3", savedPoints
        );
        telemetry.addData(
                "Auto Velocity",
                autoVelocity
        );
        if (equationReady) {
            telemetry.addData("a", "%.8f", a);
            telemetry.addData("b", "%.8f", b);
            telemetry.addData("c", "%.8f", c);
            telemetry.addData(
                    "Equation",
                    "V = %.6f*D^2 + %.6f*D + %.6f",
                    a, b, c
            );
        }
        telemetry.addLine("===== CONTROLS =====");
        telemetry.addLine("D-Pad UP/DOWN: P");
        telemetry.addLine("D-Pad LEFT/RIGHT: F");
        telemetry.addLine("B: PIDF Step");
        telemetry.addLine("LB/RB: Velocity -/+25");
        telemetry.addLine("X/Y: Distance -/+6 inches");
        telemetry.addLine("A: Save successful shot");
        telemetry.addLine("START: Auto velocity");
        telemetry.addLine("BACK: Reset calibration");
        telemetry.addLine("LT: Intake");
        telemetry.addLine("RT: Transfer");
        telemetry.update();
        // =====================================
        // SAVE BUTTON STATES
        // =====================================
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastStart = gamepad1.start;
        lastBack = gamepad1.back;
    }
    // =====================================
    // QUADRATIC CALCULATION
    // =====================================
    private void calculateQuadratic() {
        double x1 = distances[0];
        double x2 = distances[1];
        double x3 = distances[2];
        double y1 = velocities[0];
        double y2 = velocities[1];
        double y3 = velocities[2];
        // Distances must be different
        if (Math.abs(x1 - x2) < 0.001
                || Math.abs(x1 - x3) < 0.001
                || Math.abs(x2 - x3) < 0.001) {
            equationReady = false;
            return;
        }
        // Quadratic interpolation through three points
        double slope12 =
                (y2 - y1) / (x2 - x1);
        double slope23 =
                (y3 - y2) / (x3 - x2);
        a =
                (slope23 - slope12) / (x3 - x1);
        b =
                slope12 - a * (x1 + x2);
        c =
                y1 - a * x1 * x1 - b * x1;
        equationReady = true;
    }
    // =====================================
    // STOP
    // =====================================
    @Override
    public void stop() {
        shooter.setPower(0);
        transfer.setPower(0);
        intake.setPower(0);
        turret1.setPower(0);
        turret2.setPower(0);
        limelight.stop();
    }
}



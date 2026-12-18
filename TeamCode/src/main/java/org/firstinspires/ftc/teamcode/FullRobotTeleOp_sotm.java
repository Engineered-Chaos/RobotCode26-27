package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

@Disabled
@TeleOp(name = "Full Robot TeleOp Sotm", group = "OpMode")
public class FullRobotTeleOp_sotm extends OpMode {

    // Shooter State Machine
    private enum ShooterState {
        SPINNING_900,
        SPINNING_UP,
        SHOOTING
    }

    // ---------- SHOOTER (bang-bang) ----------
    private static final double REFERENCE_VOLTAGE = 12.82;
    private static final double BASE_F = 15.7;          // used to estimate hold power

    private static final double BASE_VELOCITY = 1050.0;
    private static final double SHOOT_VELOCITY = 1050.0;
    private static final double VELOCITY_TOLERANCE = 20.0;
    private static final double MIN_SPINUP_SECONDS = 0.15;
    private static final double TRANSFER_RUN_SECONDS = 2.0;

    private static final double HOLD_SCALE = 1.0;
    private static final double KICK_POWER = 1.0;
    // -----------------------------------------

    // ---------- SHOOT ON THE MOVE (SOTM) ----------
    // Robot speed at full stick (inches/sec). CALIBRATE these (see notes).
    private static final double MAX_FWD_IPS = 50.0;
    private static final double MAX_STRAFE_IPS = 40.0;
    private static final double VEL_TAU = 0.15;         // sec, how fast real speed follows the stick

    // Ball flight time = base + perInch * distance. CALIBRATE.
    private static final double TOF_BASE_SEC = 0.30;
    private static final double TOF_PER_IN = 0.004;

    private static final double LEAD_SIGN = 1.0;        // flip to -1.0 if it leads the WRONG way
    private static final double MAX_LEAD_DEG = 15.0;    // safety cap on sideways lead
    private static final double RADIAL_GAIN = 1.0;      // flywheel ticks/sec per in/sec of forward speed (0 = off)
    private static final double MAX_SPEED_ADJ = 60.0;   // cap on flywheel adjustment (ticks/sec)
    private static final double DIST_VALID_SEC = 0.5;   // how long the last distance stays usable
    // ----------------------------------------------

    // ---------- TURRET TUNING ----------
    private static final double AUTO_SIGN = -1.0;
    private static final double MANUAL_SIGN = -1.0;
    private static final double KP = 0.012;
    private static final double KD = 0.0006;
    private static final double DEADBAND_DEG = 1.0;
    private static final double MIN_POWER = 0.07;
    private static final double MAX_POWER = 0.25;   // limit for the camera correction
    private static final double MANUAL_POWER = 0.4;
    private static final double SLEW_PER_SEC = 4.0;
    private static final double MAX_STALENESS_MS = 100;

    // Gyro feedforward (gentle counter-rotation while the robot turns)
    private static final double FF_GAIN = 0.001;     // power per deg/s of robot spin
    private static final double FF_SIGN = -1.0;      // flip to 1.0 if the turret spins WITH the robot
    private static final double MAX_FF = 0.15;       // feedforward can never exceed this
    private static final double FF_FILTER = 0.3;     // smooths the gyro (lower = smoother)
    private static final double YAW_NOISE_DPS = 4.0; // ignore small spin
    private static final double FF_ACTIVE_SEC = 0.4; // how long it keeps assisting after losing the tag
    private static final double MAX_TOTAL = 0.4;     // limit for correction + feedforward combined

    // If the servos creep while stopped, nudge this (try 0.01 or -0.01)
    private static final double NEUTRAL_TRIM = 0.0;

    // Hub orientation: match how your Control Hub is mounted on the robot
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    private static final int[][] GOALS = { {31, 32}, {35, 36} };
    private static final double GOAL_LOSS_SEC = 0.5;
    private static final double HOLD_SEC = 0.15;
    private static final double AIM_TRIM_DEG = 0.0;
    // -----------------------------------

    // Hardware
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;

    private DcMotorEx shooter = null;
    private DcMotor transfer = null;
    private DcMotor intake = null;

    private Limelight3A limelight = null;
    private CRServo turret1 = null;
    private CRServo turret2 = null;
    private IMU imu = null;

    // State & Timers
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime transferTimer = new ElapsedTime();

    private ShooterState shooterState = ShooterState.SPINNING_900;
    private double targetVelocity = BASE_VELOCITY;
    private double shooterPower = 0;

    // SOTM state
    private boolean sotmEnabled = true;
    private double cmdAxial = 0, cmdLateral = 0;   // what the drive is commanding
    private double velFwd = 0, velRight = 0;       // estimated robot speed (in/sec)
    private final ElapsedTime velTimer = new ElapsedTime();
    private double lastDist = -1;
    private final ElapsedTime sinceDist = new ElapsedTime();
    private double sotmLead = 0;
    private double sotmShootVelocity = SHOOT_VELOCITY;

    // Turret tracking state
    private int lockedGoal = -1;
    private final ElapsedTime sinceGoalSeen = new ElapsedTime();
    private final double[][] gap = new double[2][2];
    private final boolean[] gapKnown = new boolean[2];

    private double lastAim = 0;
    private final ElapsedTime sinceAim = new ElapsedTime();
    private boolean everHadAim = false;

    private double prevError = 0, prevTs = -1, dErrFilt = 0;

    private double turretPower = 0;
    private double yawFilt = 0;
    private final ElapsedTime turretTimer = new ElapsedTime();

    // Turret values shown in telemetry
    private String turretStatus = "";
    private boolean turretHasAim = false;
    private double turretError = 0;
    private double turretFF = 0;

    @Override
    public void init() {
        // Initialize Drive Motors
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // Initialize Intake & Transfer
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        // Initialize Shooter (direct power control for bang-bang)
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Initialize Limelight, Turret Servos & IMU
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);

        turret1 = hardwareMap.get(CRServo.class, "turret1");
        turret2 = hardwareMap.get(CRServo.class, "turret2");

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIR, USB_DIR)));

        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Gamepad2 D-pad left/right = manual turret (overrides auto-aim)");
        telemetry.addLine("Gamepad2 B = toggle shoot-on-the-move");
    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Waiting for Start");
        telemetry.addData("Battery Voltage", "%.2fV", getBatteryVoltage());
    }

    @Override
    public void start() {
        runtime.reset();
        shooterState = ShooterState.SPINNING_900;
        targetVelocity = BASE_VELOCITY;
        transfer.setPower(0.0);

        limelight.start();
        turretTimer.reset();
        velTimer.reset();
    }

    @Override
    public void loop() {
        double batteryVoltage = getBatteryVoltage();

        if (gamepad2.bWasPressed()) sotmEnabled = !sotmEnabled;

        // 1. Mecanum Drive + robot speed estimate
        handleDrive();
        updateRobotVelocity();

        // 2. Intake
        if (gamepad2.right_trigger > 0.05) {
            intake.setPower(1.0);
        } else if (gamepad2.left_trigger > 0.05) {
            intake.setPower(-1.0);
        } else {
            intake.setPower(0.0);
        }

        // 3. Shooter State Machine
        handleShooter(batteryVoltage);

        // 4. Limelight Turret Tracking
        handleTurret();

        // 5. Telemetry
        telemetry.addData("Run Time", runtime.toString());
        telemetry.addData("Battery", "%.2fV", batteryVoltage);
        telemetry.addData("Shooter State", shooterState);
        telemetry.addData("Target / Current Vel", "%.0f / %.1f", targetVelocity, shooter.getVelocity());
        telemetry.addData("Shooter Power", "%.2f", shooterPower);
        telemetry.addData("SOTM", sotmEnabled ? "ON" : "OFF");
        telemetry.addData("Robot speed fwd / right (in/s)", "%.1f / %.1f", velFwd, velRight);
        telemetry.addData("Goal distance (in)", lastDist > 0 && sinceDist.seconds() < DIST_VALID_SEC
                ? String.format("%.1f", lastDist) : "n/a");
        telemetry.addData("Turret lead (deg)", "%.2f", sotmLead);
        telemetry.addData("Turret Status", turretStatus);
        telemetry.addData("Turret Error (deg)", turretHasAim ? String.format("%.2f", turretError) : "n/a");
        telemetry.addData("Robot spin, smoothed (deg/s)", "%.1f", yawFilt);
        telemetry.addData("Turret Feedforward", "%.3f", turretFF);
        telemetry.addData("Turret Power", "%.2f", turretPower);
    }

    @Override
    public void stop() {
        // Safe Shutdown
        turret1.setPower(0);
        turret2.setPower(0);
        shooter.setPower(0);
        transfer.setPower(0);
        intake.setPower(0);
        limelight.stop();
    }

    private double getBatteryVoltage() {
        double voltage = 0.0;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (reading > 0.0) {
                voltage = reading;
                break;
            }
        }
        if (voltage <= 0.5 || Double.isNaN(voltage) || Double.isInfinite(voltage)) {
            return REFERENCE_VOLTAGE;
        }
        return voltage;
    }

    // Bang-bang: kick power below target, calculated hold power at/above target
    private void runBangBang(double target, double voltage) {
        double velocity = shooter.getVelocity();
        double holdPower = (BASE_F * target / 32767.0) * (REFERENCE_VOLTAGE / voltage) * HOLD_SCALE;
        holdPower = Range.clip(holdPower, 0, 1);

        shooterPower = (velocity < target) ? KICK_POWER : holdPower;
        shooter.setPower(shooterPower);
    }

    private void handleDrive() {
        double axial   = -gamepad1.left_stick_y;
        double lateral =  gamepad1.left_stick_x;
        double yaw     =  gamepad1.right_stick_x;

        double frontLeftPower  = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower   = axial - lateral + yaw;
        double backRightPower  = axial + lateral - yaw;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        double fl = Range.clip(frontLeftPower, -0.75, 0.75);
        double fr = Range.clip(frontRightPower, -0.75, 0.75);
        double bl = Range.clip(backLeftPower, -0.75, 0.75);
        double br = Range.clip(backRightPower, -0.75, 0.75);

        frontLeftDrive.setPower(fl);
        frontRightDrive.setPower(fr);
        backLeftDrive.setPower(bl);
        backRightDrive.setPower(br);

        // What the wheels are actually being told to do (forward and strafe parts)
        cmdAxial = (fl + fr + bl + br) / 4.0;
        cmdLateral = (fl - fr - bl + br) / 4.0;
    }

    // Estimate robot speed from the drive command, smoothed to mimic real acceleration
    private void updateRobotVelocity() {
        double dt = velTimer.seconds();
        velTimer.reset();
        double alpha = 1.0 - Math.exp(-dt / VEL_TAU);
        velFwd   += alpha * (cmdAxial * MAX_FWD_IPS - velFwd);
        velRight += alpha * (cmdLateral * MAX_STRAFE_IPS - velRight);
    }

    private void handleShooter(double voltage) {
        // Flywheel speed adjustment for driving toward/away from the goal
        double adj = 0;
        if (sotmEnabled) {
            adj = Range.clip(RADIAL_GAIN * velFwd, -MAX_SPEED_ADJ, MAX_SPEED_ADJ);
        }
        sotmShootVelocity = SHOOT_VELOCITY - adj; // moving toward goal = slower flywheel

        // Press gamepad2 A to spin up and shoot
        if (gamepad2.aWasPressed() && shooterState == ShooterState.SPINNING_900) {
            targetVelocity = sotmShootVelocity;
            spinUpTimer.reset();
            shooterState = ShooterState.SPINNING_UP;
        }

        double currentVelocity = shooter.getVelocity();

        switch (shooterState) {
            case SPINNING_900:
                targetVelocity = BASE_VELOCITY;
                runBangBang(BASE_VELOCITY, voltage);
                transfer.setPower(0.0);
                break;

            case SPINNING_UP:
                targetVelocity = sotmShootVelocity;
                runBangBang(sotmShootVelocity, voltage);
                transfer.setPower(0.0);

                // Wait minimum spin-up time and reach target velocity window before firing
                if (spinUpTimer.seconds() >= MIN_SPINUP_SECONDS
                        && Math.abs(sotmShootVelocity - currentVelocity) <= VELOCITY_TOLERANCE) {
                    transferTimer.reset();
                    shooterState = ShooterState.SHOOTING;
                }
                break;

            case SHOOTING:
                targetVelocity = sotmShootVelocity;
                runBangBang(sotmShootVelocity, voltage); // recovers fast when a ball slows the wheel
                intake.setPower(1.0);
                transfer.setPower(0.6);

                // Run transfer for TRANSFER_RUN_SECONDS, then return to idle speed
                if (transferTimer.seconds() >= TRANSFER_RUN_SECONDS) {
                    transfer.setPower(0.0);
                    targetVelocity = BASE_VELOCITY;
                    shooterState = ShooterState.SPINNING_900;
                }
                break;
        }
    }

    private int goalOf(int id) {
        for (int g = 0; g < GOALS.length; g++) {
            if (GOALS[g][0] == id || GOALS[g][1] == id) return g;
        }
        return -1;
    }

    // Horizontal distance (inches) from the camera to a tag
    private double tagDistanceIn(LLResultTypes.FiducialResult t) {
        Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
        return Math.hypot(p.x, p.z);
    }

    private void handleTurret() {
        double dt = turretTimer.seconds();
        turretTimer.reset();

        // ---------- VISION ----------
        boolean freshAim = false;
        double aim = 0;
        double frameTs = -1;
        String mode = "";

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid() && result.getStaleness() < MAX_STALENESS_MS) {
            frameTs = result.getTimestamp();
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();

            boolean lockedVisible = false;
            for (LLResultTypes.FiducialResult t : tags) {
                if (goalOf(t.getFiducialId()) == lockedGoal) { lockedVisible = true; break; }
            }
            if (lockedVisible) {
                sinceGoalSeen.reset();
            } else if (lockedGoal == -1 || sinceGoalSeen.seconds() > GOAL_LOSS_SEC) {
                LLResultTypes.FiducialResult best = null;
                for (LLResultTypes.FiducialResult t : tags) {
                    if (goalOf(t.getFiducialId()) != -1
                            && (best == null || t.getTargetArea() > best.getTargetArea())) {
                        best = t;
                    }
                }
                if (best != null) {
                    lockedGoal = goalOf(best.getFiducialId());
                    sinceGoalSeen.reset();
                }
            }

            if (lockedGoal != -1) {
                LLResultTypes.FiducialResult a = null, b = null;
                for (LLResultTypes.FiducialResult t : tags) {
                    if (t.getFiducialId() == GOALS[lockedGoal][0]) a = t;
                    if (t.getFiducialId() == GOALS[lockedGoal][1]) b = t;
                }
                if (a != null && b != null) {
                    aim = (a.getTargetXDegrees() + b.getTargetXDegrees()) / 2.0;
                    double half = (b.getTargetXDegrees() - a.getTargetXDegrees()) / 2.0;
                    gap[lockedGoal][0] = half;
                    gap[lockedGoal][1] = -half;
                    gapKnown[lockedGoal] = true;
                    lastDist = (tagDistanceIn(a) + tagDistanceIn(b)) / 2.0;
                    sinceDist.reset();
                    mode = "MIDPOINT";
                    freshAim = true;
                } else if (a != null || b != null) {
                    LLResultTypes.FiducialResult one = (a != null) ? a : b;
                    int idx = (a != null) ? 0 : 1;
                    aim = one.getTargetXDegrees() + (gapKnown[lockedGoal] ? gap[lockedGoal][idx] : 0);
                    lastDist = tagDistanceIn(one);
                    sinceDist.reset();
                    mode = "ONE TAG";
                    freshAim = true;
                }
            }
        }

        // ---------- SOTM: sideways lead ----------
        sotmLead = 0;
        if (sotmEnabled && lastDist > 12 && sinceDist.seconds() < DIST_VALID_SEC) {
            double flightTime = TOF_BASE_SEC + TOF_PER_IN * lastDist;
            double ballSpeedToGoal = lastDist / flightTime;           // in/sec
            sotmLead = Math.toDegrees(Math.atan2(velRight, ballSpeedToGoal));
            sotmLead = Range.clip(sotmLead, -MAX_LEAD_DEG, MAX_LEAD_DEG);
        }

        boolean hasAim = false;
        boolean holding = false;
        double error = 0;
        if (freshAim) {
            // Hold the goal slightly off-center, opposite the sideways drift
            error = aim + AIM_TRIM_DEG - LEAD_SIGN * sotmLead;
            lastAim = error;
            sinceAim.reset();
            everHadAim = true;
            hasAim = true;

            // Update the error rate only when a NEW camera frame arrives
            if (prevTs >= 0 && frameTs > prevTs) {
                double rate = (error - prevError) / ((frameTs - prevTs) / 1000.0);
                dErrFilt = 0.5 * dErrFilt + 0.5 * rate;
            }
            if (frameTs != prevTs) { prevError = error; prevTs = frameTs; }
        } else {
            dErrFilt = 0;
            prevTs = -1;
            if (everHadAim && sinceAim.seconds() < HOLD_SEC) {
                error = lastAim;
                mode = "HOLDING";
                hasAim = true;
                holding = true;
            }
        }

        // ---------- CONTROL ----------
        boolean manual = gamepad2.dpad_right || gamepad2.dpad_left;
        double fb;      // camera correction (or manual)
        String status;

        if (manual) {
            double dir = gamepad2.dpad_right ? 0.5 : -0.5;
            fb = dir * MANUAL_POWER * MANUAL_SIGN;
            status = "MANUAL";
        } else if (hasAim) {
            if (holding || Math.abs(error) < DEADBAND_DEG) {
                fb = 0; // never drive on a stale error
            } else {
                fb = (KP * error + KD * dErrFilt) * AUTO_SIGN;
                if (Math.abs(fb) < MIN_POWER) fb = Math.signum(fb) * MIN_POWER;
                fb = Range.clip(fb, -MAX_POWER, MAX_POWER);
            }
            status = "AUTO - " + mode;
        } else {
            fb = 0;
            status = "NO TARGET (use D-pad)";
        }

        // Gyro feedforward: gentle counter-rotation against the robot's spin
        AngularVelocity av = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
        double yawRate = av.zRotationRate;
        yawFilt += FF_FILTER * (yawRate - yawFilt);

        double ff = 0;
        if (!manual && everHadAim && sinceAim.seconds() < FF_ACTIVE_SEC
                && Math.abs(yawFilt) > YAW_NOISE_DPS) {
            ff = Range.clip(FF_SIGN * FF_GAIN * yawFilt, -MAX_FF, MAX_FF);
        }

        double target = Range.clip(fb + ff, -MAX_TOTAL, MAX_TOTAL);

        // Ramp up gently, but slow down instantly
        boolean slowing = Math.abs(target) < Math.abs(turretPower)
                && (target == 0 || Math.signum(target) == Math.signum(turretPower));
        if (slowing) {
            turretPower = target;
        } else {
            double maxStep = SLEW_PER_SEC * dt;
            turretPower += Range.clip(target - turretPower, -maxStep, maxStep);
        }

        double out = Range.clip(turretPower + NEUTRAL_TRIM, -1, 1);
        turret1.setPower(out);
        turret2.setPower(out);

        // Save values for telemetry
        turretStatus = status;
        turretHasAim = hasAim;
        turretError = error;
        turretFF = ff;
    }
}
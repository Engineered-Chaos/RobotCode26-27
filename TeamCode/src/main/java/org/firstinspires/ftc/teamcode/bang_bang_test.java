package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Disabled
@TeleOp(name = "Shooter Test", group = "Test")
public class bang_bang_test extends OpMode {

    private enum ShooterState { OFF, IDLE, SPINNING_UP, SHOOTING }

    // ---------- STARTING VALUES (all adjustable live, see controls) ----------
    private static final double REFERENCE_VOLTAGE = 12.82;
    private static final double BASE_F = 15.7;          // your old tuned F, used to estimate hold power

    private static final double IDLE_VELOCITY = 900.0;
    private double shootVelocity = 1050.0;              // dpad up/down
    private double holdScale = 1.0;                     // dpad left/right (multiplies hold power)
    private double kickPower = 1.0;                     // X lowers, Y raises

    private static final double VELOCITY_TOLERANCE = 20.0;
    private static final double MIN_SPINUP_SECONDS = 0.15;
    private static final double TRANSFER_RUN_SECONDS = 2.0;
    // -------------------------------------------------------------------------

    private DcMotorEx shooter;
    private DcMotor transfer, intake;

    private ShooterState state = ShooterState.OFF;
    private double targetVelocity = 0;
    private double shooterPower = 0;

    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime transferTimer = new ElapsedTime();

    // Measurements
    private double lastSpinUpSec = 0;
    private boolean spinUpMeasured = true;
    private double minVelDuringShot = 0;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // we control power directly
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        telemetry.addLine("Controls (gamepad1):");
        telemetry.addLine("A = idle (900)   B = flywheel off   RIGHT BUMPER = spin up + shoot");
        telemetry.addLine("D-pad up/down = shoot speed +/-10");
        telemetry.addLine("D-pad right/left = hold power scale +/-0.01");
        telemetry.addLine("Y/X = kick power +/-0.05");
    }

    @Override
    public void loop() {
        double voltage = getBatteryVoltage();
        double velocity = shooter.getVelocity();

        // ---------- Live tuning ----------
        if (gamepad1.dpadUpWasPressed())    shootVelocity += 10;
        if (gamepad1.dpadDownWasPressed())  shootVelocity -= 10;
        if (gamepad1.dpadRightWasPressed()) holdScale += 0.01;
        if (gamepad1.dpadLeftWasPressed())  holdScale -= 0.01;
        if (gamepad1.yWasPressed())         kickPower += 0.05;
        if (gamepad1.xWasPressed())         kickPower -= 0.05;
        shootVelocity = Range.clip(shootVelocity, 100, 2000);
        holdScale = Range.clip(holdScale, 0.5, 1.5);
        kickPower = Range.clip(kickPower, 0.3, 1.0);

        // ---------- Buttons ----------
        if (gamepad1.aWasPressed() && state != ShooterState.SHOOTING) {
            state = ShooterState.IDLE;
        }
        if (gamepad1.bWasPressed() && state != ShooterState.SHOOTING) {
            state = ShooterState.OFF;
        }
        if (gamepad1.rightBumperWasPressed()
                && (state == ShooterState.IDLE || state == ShooterState.OFF)) {
            spinUpTimer.reset();
            spinUpMeasured = false;
            state = ShooterState.SPINNING_UP;
        }

        // ---------- State machine ----------
        switch (state) {
            case OFF:
                targetVelocity = 0;
                shooterPower = 0;
                shooter.setPower(0);
                transfer.setPower(0);
                intake.setPower(0);
                break;

            case IDLE:
                targetVelocity = IDLE_VELOCITY;
                runBangBang(targetVelocity, voltage, velocity);
                transfer.setPower(0);
                intake.setPower(0);
                break;

            case SPINNING_UP:
                targetVelocity = shootVelocity;
                runBangBang(targetVelocity, voltage, velocity);
                transfer.setPower(0);
                if (spinUpTimer.seconds() >= MIN_SPINUP_SECONDS
                        && Math.abs(shootVelocity - velocity) <= VELOCITY_TOLERANCE) {
                    lastSpinUpSec = spinUpTimer.seconds();
                    spinUpMeasured = true;
                    minVelDuringShot = velocity;
                    transferTimer.reset();
                    state = ShooterState.SHOOTING;
                }
                break;

            case SHOOTING:
                targetVelocity = shootVelocity;
                runBangBang(targetVelocity, voltage, velocity);
                intake.setPower(1.0);
                transfer.setPower(0.6);
                minVelDuringShot = Math.min(minVelDuringShot, velocity);
                if (transferTimer.seconds() >= TRANSFER_RUN_SECONDS) {
                    transfer.setPower(0);
                    intake.setPower(0);
                    state = ShooterState.IDLE;
                }
                break;
        }

        // ---------- Telemetry ----------
        telemetry.addData("State", state);
        telemetry.addData("Target / Current Vel", "%.0f / %.1f", targetVelocity, velocity);
        telemetry.addData("Error", "%.1f", targetVelocity - velocity);
        telemetry.addData("Shooter Power", "%.2f", shooterPower);
        telemetry.addData("Battery", "%.2fV", voltage);
        telemetry.addLine("--- Tunable (live) ---");
        telemetry.addData("Shoot velocity", "%.0f", shootVelocity);
        telemetry.addData("Hold scale", "%.2f", holdScale);
        telemetry.addData("Kick power", "%.2f", kickPower);
        telemetry.addLine("--- Results ---");
        telemetry.addData("Last spin-up time (s)", "%.2f%s", lastSpinUpSec, spinUpMeasured ? "" : " (measuring...)");
        telemetry.addData("Lowest vel during shot", "%.0f", minVelDuringShot);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setPower(0);
        transfer.setPower(0);
        intake.setPower(0);
    }

    // Bang-bang: kick power below target, calculated hold power at/above target
    private void runBangBang(double target, double voltage, double velocity) {
        double holdPower = (BASE_F * target / 32767.0) * (REFERENCE_VOLTAGE / voltage) * holdScale;
        holdPower = Range.clip(holdPower, 0, 1);

        shooterPower = (velocity < target) ? kickPower : holdPower;
        shooter.setPower(shooterPower);
    }

    private double getBatteryVoltage() {
        double voltage = 0.0;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (reading > 0.0) { voltage = reading; break; }
        }
        if (voltage <= 0.5 || Double.isNaN(voltage) || Double.isInfinite(voltage)) {
            return REFERENCE_VOLTAGE;
        }
        return voltage;
    }
}
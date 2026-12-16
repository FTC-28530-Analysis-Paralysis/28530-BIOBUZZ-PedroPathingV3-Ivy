package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

/**
 * CatapultSubsystem for Everybot dual-motor catapult launcher using a single unified
 * Asymmetrical Velocity-PIDF launch controller and position-PIDF return controller.
 */
public class CatapultSubsystem {

    private DcMotorEx leftCatapult = null;
    private DcMotorEx rightCatapult = null;

    // Encoder ticks per revolution for GoBILDA 223 RPM Motor (5203 Series)
    public static final double TICKS_PER_REV = 751.8;

    // Target angle constants (in degrees)
    public static double REST_ANGLE_DEGREES   = 0.0;
    public static double LAUNCH_ANGLE_DEGREES = 70.0; // Gobilda 223rpm motor target launch release angle

    public enum Mode {
        LAUNCHING,   // Forward stroke: Velocity-PIDF launch control
        RETRACTING,  // Return stroke: Position-PIDF return control
        HOLD         // Idle / 0.0 power at home
    }

    // PIDF & Target Velocity Configuration Structure
    public static class BallPidfConfig {
        public double kV;                  // Velocity Proportional gain (deg/sec error)
        public double kI;                  // Position Integral gain (return stroke)
        public double kD;                  // Derivative gain (damping)
        public double kF;                  // Cosine feedforward gain for arm gravity
        public double maxPower;            // Maximum power cap
        public double targetVelocityDegSec; // Target launch release velocity (deg/sec)

        public BallPidfConfig(double kV, double kI, double kD, double kF, double maxPower, double targetVelocityDegSec) {
            this.kV = kV;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
            this.maxPower = maxPower;
            this.targetVelocityDegSec = targetVelocityDegSec;
        }
    }

    // Unified Launch Velocity-PIDF Parameters (Single tuning configuration for all payload combinations)
    public static BallPidfConfig PIDF_LAUNCH = new BallPidfConfig(0.0035, 0.0001, 0.0006, 0.07, 1.00, 1000.0);

    // Return Position-PIDF Configuration (high return power to overcome rubber bands)
    public static BallPidfConfig PIDF_RETURN = new BallPidfConfig(0.015, 0.0, 0.0005, 0.0, 1.00, 0.0);

    // Controller State
    private Mode currentMode = Mode.HOLD;
    private double previousLaunchVelocity = 0.0;
    private double currentLaunchPeakVelocity = 0.0;
    private double targetAngleDegrees = REST_ANGLE_DEGREES;
    private BallPidfConfig activeConfig = PIDF_RETURN;

    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastVelError = 0.0;
    private final ElapsedTime pidfTimer = new ElapsedTime();
    private final ElapsedTime commandTimer = new ElapsedTime();

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        try {
            leftCatapult = hardwareMap.get(DcMotorEx.class, "catapult1");
            rightCatapult = hardwareMap.get(DcMotorEx.class, "catapult2");

            leftCatapult.setDirection(DcMotor.Direction.FORWARD);   // Forward pivots DOWN to rest
            rightCatapult.setDirection(DcMotor.Direction.REVERSE);  // Reverse pivots DOWN to rest

            leftCatapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightCatapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            leftCatapult.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightCatapult.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            leftCatapult.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightCatapult.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            pidfTimer.reset();
        } catch (Exception e) {
            if (telemetry != null) {
                telemetry.addLine("Catapult Hardware Unconfigured (catapult1 / catapult2)");
            }
        }
    }

    public enum TuneParameter {
        LAUNCH_KV("kV (Vel Prop Gain)", 0.0005),
        LAUNCH_KD("kD (Vel Deriv Damping)", 0.0002),
        LAUNCH_KF("kF (Gravity Feedforward)", 0.01),
        TARGET_VELOCITY("Target Velocity (deg/s)", 15.0),
        LAUNCH_MAX_POWER("Launch Max Power Cap", 0.02),
        RETURN_KP("Return Position kP", 0.002),
        RETURN_KD("Return Position kD", 0.0002),
        RETURN_MAX_POWER("Return Max Power Cap", 0.02);

        private final String labelName;
        private final double step;

        TuneParameter(String labelName, double step) {
            this.labelName = labelName;
            this.step = step;
        }

        public String getLabel() { return labelName; }
        public double getStep() { return step; }
    }

    public void adjustParameter(TuneParameter param, double direction) {
        double step = param.getStep() * Math.signum(direction);

        switch (param) {
            case LAUNCH_KV:
                PIDF_LAUNCH.kV = Math.max(0.0001, Math.min(0.050, PIDF_LAUNCH.kV + step));
                break;
            case LAUNCH_KD:
                PIDF_LAUNCH.kD = Math.max(0.0001, Math.min(0.020, PIDF_LAUNCH.kD + step));
                break;
            case LAUNCH_KF:
                PIDF_LAUNCH.kF = Math.max(0.00, Math.min(0.30, PIDF_LAUNCH.kF + step));
                break;
            case TARGET_VELOCITY:
                PIDF_LAUNCH.targetVelocityDegSec = Math.max(100.0, Math.min(1000.0, PIDF_LAUNCH.targetVelocityDegSec + step));
                break;
            case LAUNCH_MAX_POWER:
                PIDF_LAUNCH.maxPower = Math.max(0.10, Math.min(1.00, PIDF_LAUNCH.maxPower + step));
                break;
            case RETURN_KP:
                PIDF_RETURN.kV = Math.max(0.001, Math.min(0.200, PIDF_RETURN.kV + step));
                break;
            case RETURN_KD:
                PIDF_RETURN.kD = Math.max(0.0001, Math.min(0.020, PIDF_RETURN.kD + step));
                break;
            case RETURN_MAX_POWER:
                PIDF_RETURN.maxPower = Math.max(0.10, Math.min(1.00, PIDF_RETURN.maxPower + step));
                break;
        }
    }

    /**
     * Configures catapult for a Velocity-PIDF launch sequence.
     */
    public void setLaunchConfig() {
        this.targetAngleDegrees = LAUNCH_ANGLE_DEGREES;
        this.activeConfig = PIDF_LAUNCH;
        this.currentMode = Mode.LAUNCHING;
        currentLaunchPeakVelocity = 0.0;

        integralSum = 0.0;
        lastError = 0.0;
        lastVelError = 0.0;
        pidfTimer.reset();
        commandTimer.reset();
    }

    /**
     * Configures Position-PIDF for returning the catapult back down to home position.
     */
    public void setReturnConfig() {
        this.targetAngleDegrees = REST_ANGLE_DEGREES;
        this.activeConfig = PIDF_RETURN;
        this.currentMode = Mode.RETRACTING;
        integralSum = 0.0;
        lastError = 0.0;
        pidfTimer.reset();
        commandTimer.reset();
    }

    public Mode getCurrentMode() {
        return currentMode;
    }

    public static double degreesToTicks(double degrees) {
        return (TICKS_PER_REV * degrees) / 360.0;
    }

    public static double ticksToDegrees(double ticks) {
        return (360.0 * ticks) / TICKS_PER_REV;
    }

    /**
     * Returns current average catapult arm angle in degrees.
     */
    public double getCurrentAngleDegrees() {
        if (leftCatapult == null) return 0.0;
        double currentTicks = -leftCatapult.getCurrentPosition(); // Negated so upward movement reads as positive degrees
        return ticksToDegrees(currentTicks);
    }

    /**
     * Returns current arm velocity in degrees per second.
     */
    public double getCurrentVelocityDegPerSec() {
        if (leftCatapult == null) return 0.0;
        double ticksPerSec = leftCatapult.getVelocity();
        return Math.abs(ticksToDegrees(ticksPerSec));
    }

    public boolean isAtTargetAngle(double toleranceDegrees) {
        return Math.abs(targetAngleDegrees - getCurrentAngleDegrees()) <= toleranceDegrees;
    }

    /**
     * Periodic catapult update method:
     * - LAUNCHING: Continuous Velocity-PIDF Control. Smoothly regulates arm launch speed.
     * - RETRACTING: Controlled Position-PIDF return down to home position.
     * - HOLD: 0.0 power at rest.
     */
    public void update() {
        if (leftCatapult == null || rightCatapult == null) return;

        double currentAngle = getCurrentAngleDegrees();

        if (currentMode == Mode.LAUNCHING) {
            double currentVel = getCurrentVelocityDegPerSec();
            currentLaunchPeakVelocity = Math.max(currentLaunchPeakVelocity, currentVel);

            if (currentAngle >= targetAngleDegrees || commandTimer.milliseconds() > 300) {
                previousLaunchVelocity = currentLaunchPeakVelocity;
                setReturnConfig();
                return;
            }

            double dt = pidfTimer.seconds();
            pidfTimer.reset();
            if (dt <= 0.0 || dt > 0.2) dt = 0.02;

            double velError = activeConfig.targetVelocityDegSec - currentVel;

            double pVel = activeConfig.kV * velError;
            double velDerivative = (velError - lastVelError) / dt;
            lastVelError = velError;
            double dVel = activeConfig.kD * velDerivative;
            double fGravity = activeConfig.kF * Math.cos(Math.toRadians(currentAngle));

            double power = -(pVel + dVel + fGravity);

            if (velError > 0) {
                power = Math.min(-0.35, power);
            }

            power = Math.max(-activeConfig.maxPower, Math.min(activeConfig.maxPower, power));

            leftCatapult.setPower(power);
            rightCatapult.setPower(power);

        } else if (currentMode == Mode.RETRACTING) {
            double dt = pidfTimer.seconds();
            pidfTimer.reset();
            if (dt <= 0.0 || dt > 0.2) dt = 0.02;

            double error = currentAngle - targetAngleDegrees; // Positive when above target (0)
            double pTerm = activeConfig.kV * error;

            integralSum += error * dt;
            integralSum = Math.max(-200.0, Math.min(200.0, integralSum));
            double iTerm = activeConfig.kI * integralSum;

            double dTerm = activeConfig.kD * ((error - lastError) / dt);
            lastError = error;

            double fTerm = activeConfig.kF * Math.cos(Math.toRadians(currentAngle));

            double power = pTerm + iTerm + dTerm + fTerm;
            //power = -power; // Invert power direction for correct retraction
            power = Math.max(-activeConfig.maxPower, Math.min(activeConfig.maxPower, power));

            if (currentAngle <= REST_ANGLE_DEGREES + 2.0 || commandTimer.milliseconds() > 2000) {
                currentMode = Mode.HOLD;
                stop();
            } else {
                leftCatapult.setPower(power);
                rightCatapult.setPower(power);
            }
        } else {
            stop();
        }
    }

    public void stop() {
        if (leftCatapult != null && rightCatapult != null) {
            leftCatapult.setPower(0.0);
            rightCatapult.setPower(0.0);
        }
    }

    /**
     * Outputs diagnostic telemetry on Driver Station for catapult testing.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (leftCatapult == null) {
            telemetry.addData("Catapult", "NOT CONFIGURED");
            return;
        }

        telemetry.addData("Catapult Mode / Angle", "%s | Current: %.1f° / Target: %.1f°",
                currentMode.name(), getCurrentAngleDegrees(), targetAngleDegrees);
        telemetry.addData("Catapult Velocity (Current / Target)", "%.1f°/s / %.1f°/s",
                getCurrentVelocityDegPerSec(), activeConfig.targetVelocityDegSec);
        telemetry.addData("Catapult Motor Power", "L: %.2f | R: %.2f",
                leftCatapult.getPower(), rightCatapult.getPower());
        telemetry.addData("Previous Launch Velocity", "%.1f°/s", previousLaunchVelocity);

        telemetry.addLine("--- UNIFIED CATAPULT PIDF CONFIGURATION ---");
        telemetry.addLine(String.format(Locale.US, "Launch: kV=%.4f | kD=%.4f | kF=%.2f | TargetVel=%.0f°/s | MaxP=%.2f",
                PIDF_LAUNCH.kV, PIDF_LAUNCH.kD, PIDF_LAUNCH.kF, PIDF_LAUNCH.targetVelocityDegSec, PIDF_LAUNCH.maxPower));
        telemetry.addLine(String.format(Locale.US, "Return: kP=%.4f | kD=%.4f | MaxP=%.2f",
                PIDF_RETURN.kV, PIDF_RETURN.kD, PIDF_RETURN.maxPower));
    }

    // =========================================================================
    // IVY COMMANDS
    // =========================================================================

    /**
     * Ivy Command to execute a full-impulse catapult launch.
     */
    public Command launchCommand() {
        return sequential(
                instant(this::setLaunchConfig),
                waitUntil(() -> currentMode == Mode.HOLD || commandTimer.milliseconds() > 700)
        );
    }

    /**
     * Overloaded helper for backward compatibility.
     */
    public Command launchCommand(int ballCount) {
        return launchCommand();
    }

    /**
     * Ivy Command to reset catapult back to home position (0°).
     */
    public Command retractToHomeCommand() {
        return sequential(
                instant(this::setReturnConfig),
                waitUntil(() -> currentMode == Mode.HOLD || commandTimer.milliseconds() > 500)
        );
    }
}

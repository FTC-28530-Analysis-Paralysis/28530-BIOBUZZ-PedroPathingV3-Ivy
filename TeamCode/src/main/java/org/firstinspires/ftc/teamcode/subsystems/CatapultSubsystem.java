package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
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
 * CatapultSubsystem manages an Everybot dual-motor catapult launcher mechanism.
 * <p>
 * Features an asymmetrical dual-mode controller architecture:
 * <ul>
 *     <li><b>LAUNCHING stroke:</b> Regulated using a Velocity-PIDF launch controller with cosine-based
 *         gravity feedforward ({@code kF}) to maintain explosive, repeatable release speeds.</li>
 *     <li><b>RETRACTING stroke:</b> Controlled using a Position-PIDF return controller to pull the catapult
 *         arm safely back down to home position against rubber band tension.</li>
 *     <li><b>HOLD / Idle:</b> Holds 0.0 power at home position when rest position is reached.</li>
 * </ul>
 * <p>
 * Integrated with FTC Dashboard ({@code @Config}) for live web-based tuning (http://192.168.43.1:8080/dash),
 * real-time graphical plot streaming, and full Ivy {@link Command} integration.
 */
@Config
public class CatapultSubsystem {

    /** Left catapult motor hardware instance ("catapult1"). */
    private DcMotorEx leftCatapult = null;

    /** Right catapult motor hardware instance ("catapult2"). */
    private DcMotorEx rightCatapult = null;

    /** Encoder ticks per revolution for GoBILDA 223 RPM Motor (5203 Series). */
    public static final double TICKS_PER_REV = 751.8;

    /** Target rest position angle in degrees (home position). Live editable via FTC Dashboard. */
    public static double REST_ANGLE_DEGREES   = 0.0;

    /** Target launch release position angle in degrees. Live editable via FTC Dashboard. */
    public static double LAUNCH_ANGLE_DEGREES = 70.0;

    // =========================================================================
    // FTC DASHBOARD LIVE TUNABLE PARAMETERS (@Config)
    // =========================================================================

    /** Launch Velocity Proportional gain (kV). Live editable via FTC Dashboard. */
    public static double LAUNCH_KV = 0.0035;

    /** Launch Integral gain (kI). Live editable via FTC Dashboard. */
    public static double LAUNCH_KI = 0.0001;

    /** Launch Velocity Derivative damping gain (kD). Live editable via FTC Dashboard. */
    public static double LAUNCH_KD = 0.0006;

    /** Launch Cosine gravity feedforward gain (kF). Live editable via FTC Dashboard. */
    public static double LAUNCH_KF = 0.07;

    /** Launch motor maximum power limit cap [0.10 - 1.00]. Live editable via FTC Dashboard. */
    public static double LAUNCH_MAX_POWER = 1.00;

    /** Target launch release velocity in degrees per second (deg/sec). Live editable via FTC Dashboard. */
    public static double LAUNCH_TARGET_VELOCITY = 1200.0;

    /** Return Position Proportional gain (kP). Live editable via FTC Dashboard. */
    public static double RETURN_KP = 0.0310;

    /** Return Integral gain (kI). Live editable via FTC Dashboard. */
    public static double RETURN_KI = 0.0;

    /** Return Position Derivative damping gain (kD). Live editable via FTC Dashboard. */
    public static double RETURN_KD = 0.0015;

    /** Return motor maximum power limit cap [0.10 - 1.00]. Live editable via FTC Dashboard. */
    public static double RETURN_MAX_POWER = 1.00;

    /**
     * Operational control states for the catapult mechanism.
     */
    public enum Mode {
        /** Forward launch stroke operating under Velocity-PIDF control. */
        LAUNCHING,

        /** Return stroke operating under Position-PIDF control back to rest position. */
        RETRACTING,

        /** Idle state with zero power applied to motors at rest. */
        HOLD
    }

    /**
     * Configuration data structure holding PIDF gains, maximum power cap,
     * and target release velocity for catapult operations.
     */
    public static class BallPidfConfig {
        /** Proportional gain (velocity error in deg/sec or position error in degrees). */
        public double kV;

        /** Integral gain for accumulated error correction (position return stroke). */
        public double kI;

        /** Derivative gain for damping rate of error change. */
        public double kD;

        /** Cosine feedforward gain to compensate for arm gravity torque. */
        public double kF;

        /** Maximum motor power cap output [-1.0, 1.0]. */
        public double maxPower;

        /** Target launch release velocity in degrees per second (deg/sec). */
        public double targetVelocityDegSec;

        /**
         * Constructs a new {@code BallPidfConfig} parameter container.
         *
         * @param kV                   Proportional gain
         * @param kI                   Integral gain
         * @param kD                   Derivative damping gain
         * @param kF                   Cosine gravity feedforward gain
         * @param maxPower             Maximum motor power output limit [0.0 - 1.0]
         * @param targetVelocityDegSec Target launch release velocity (deg/sec)
         */
        public BallPidfConfig(double kV, double kI, double kD, double kF, double maxPower, double targetVelocityDegSec) {
            this.kV = kV;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
            this.maxPower = maxPower;
            this.targetVelocityDegSec = targetVelocityDegSec;
        }
    }

    /**
     * Unified Launch Velocity-PIDF Parameters.
     * Single tuning configuration for launch stroke execution across all payload combinations.
     * Kept private so FTC Dashboard @Config only exposes the top-level LAUNCH_* fields.
     */
    private static final BallPidfConfig PIDF_LAUNCH = new BallPidfConfig(
            LAUNCH_KV, LAUNCH_KI, LAUNCH_KD, LAUNCH_KF, LAUNCH_MAX_POWER, LAUNCH_TARGET_VELOCITY);

    /**
     * Return Position-PIDF Configuration.
     * Provides position return control to overcome rubber band tension back to home.
     * Kept private so FTC Dashboard @Config only exposes the top-level RETURN_* fields.
     */
    private static final BallPidfConfig PIDF_RETURN = new BallPidfConfig(
            RETURN_KP, RETURN_KI, RETURN_KD, 0.0, RETURN_MAX_POWER, 0.0);

    /** Active operational state mode. */
    private Mode currentMode = Mode.HOLD;

    /** Peak velocity (deg/sec) measured during the previous completed launch stroke. */
    private double previousLaunchVelocity = 0.0;

    /** Peak velocity (deg/sec) tracked during the currently active launch stroke. */
    private double currentLaunchPeakVelocity = 0.0;

    /** Low-pass filtered velocity (deg/sec) for noise-free peak detection. */
    private double smoothedVelocityDegPerSec = 0.0;

    /** Target catapult arm angle in degrees for the current operational mode. */
    private double targetAngleDegrees = REST_ANGLE_DEGREES;

    /** Active PIDF configuration set being applied during {@link #update()}. */
    private BallPidfConfig activeConfig = PIDF_RETURN;

    /** Accumulated error integral sum for position controller anti-windup. */
    private double integralSum = 0.0;

    /** Last position error for derivative term calculation in position control. */
    private double lastError = 0.0;

    /** Last velocity error for derivative term calculation in velocity control. */
    private double lastVelError = 0.0;

    /** Recorded P-term output from the last PID calculation for Dashboard graphing. */
    private double lastPTerm = 0.0;

    /** Recorded D-term output from the last PID calculation for Dashboard graphing. */
    private double lastDTerm = 0.0;

    /** Recorded F-gravity feedforward term from the last PID calculation for Dashboard graphing. */
    private double lastFTerm = 0.0;

    /** Timer for measuring loop delta time (dt) in PID calculations. */
    private final ElapsedTime pidfTimer = new ElapsedTime();

    /** Timer for safety timeouts during launch and return execution commands. */
    private final ElapsedTime commandTimer = new ElapsedTime();

    /**
     * Synchronizes internal PIDF configuration objects with static `@Config` fields.
     * Allows live tuning directly from the FTC Dashboard web interface.
     */
    public void syncDashboardConfig() {
        PIDF_LAUNCH.kV = LAUNCH_KV;
        PIDF_LAUNCH.kI = LAUNCH_KI;
        PIDF_LAUNCH.kD = LAUNCH_KD;
        PIDF_LAUNCH.kF = LAUNCH_KF;
        PIDF_LAUNCH.maxPower = LAUNCH_MAX_POWER;
        PIDF_LAUNCH.targetVelocityDegSec = LAUNCH_TARGET_VELOCITY;

        PIDF_RETURN.kV = RETURN_KP;
        PIDF_RETURN.kI = RETURN_KI;
        PIDF_RETURN.kD = RETURN_KD;
        PIDF_RETURN.maxPower = RETURN_MAX_POWER;
    }

    /**
     * Pushes current internal PIDF configuration values into static `@Config` fields,
     * keeping gamepad Driver Station tuning and Web Dashboard inputs in sync.
     */
    public void pushToDashboardConfig() {
        LAUNCH_KV = PIDF_LAUNCH.kV;
        LAUNCH_KI = PIDF_LAUNCH.kI;
        LAUNCH_KD = PIDF_LAUNCH.kD;
        LAUNCH_KF = PIDF_LAUNCH.kF;
        LAUNCH_MAX_POWER = PIDF_LAUNCH.maxPower;
        LAUNCH_TARGET_VELOCITY = PIDF_LAUNCH.targetVelocityDegSec;

        RETURN_KP = PIDF_RETURN.kV;
        RETURN_KI = PIDF_RETURN.kI;
        RETURN_KD = PIDF_RETURN.kD;
        RETURN_MAX_POWER = PIDF_RETURN.maxPower;

        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            dashboard.updateConfig();
        }
    }

    /**
     * Initializes catapult hardware, configures motor directions, resets encoders,
     * and sets zero-power brake behaviors.
     *
     * @param hardwareMap FTC hardware map to fetch motor hardware objects ("catapult1", "catapult2")
     * @param telemetry   Telemetry interface for logging hardware configuration errors (may be null)
     */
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

            syncDashboardConfig();
            pidfTimer.reset();
        } catch (Exception e) {
            if (telemetry != null) {
                telemetry.addLine("Catapult Hardware Unconfigured (catapult1 / catapult2)");
            }
        }
    }

    /**
     * Configurable parameters for live runtime PIDF tuning via Driver Station controls.
     */
    public enum TuneParameter {
        /** Launch Velocity Proportional gain (kV). */
        LAUNCH_KV("kV (Vel Prop Gain)", 0.0005),

        /** Launch Velocity Derivative damping gain (kD). */
        LAUNCH_KD("kD (Vel Deriv Damping)", 0.0002),

        /** Launch Cosine gravity feedforward gain (kF). */
        LAUNCH_KF("kF (Gravity Feedforward)", 0.01),

        /** Target launch release velocity in degrees/second. */
        TARGET_VELOCITY("Target Velocity (deg/s)", 15.0),

        /** Launch motor maximum power limit cap. */
        LAUNCH_MAX_POWER("Launch Max Power Cap", 0.02),

        /** Return Position Proportional gain (kP). */
        RETURN_KP("Return Position kP", 0.002),

        /** Return Position Derivative damping gain (kD). */
        RETURN_KD("Return Position kD", 0.0002),

        /** Return motor maximum power limit cap. */
        RETURN_MAX_POWER("Return Max Power Cap", 0.02);

        private final String labelName;
        private final double step;

        TuneParameter(String labelName, double step) {
            this.labelName = labelName;
            this.step = step;
        }

        /** @return Human-readable descriptive label for Driver Station telemetry. */
        public String getLabel() { return labelName; }

        /** @return Incremental adjustment step size for tuning. */
        public double getStep() { return step; }
    }

    /**
     * Adjusts the specified tuning parameter in positive or negative direction by its defined step size.
     * Clamps values to safe operating bounds and syncs with FTC Dashboard `@Config`.
     *
     * @param param     Tuning parameter enum constant to modify
     * @param direction Positive value to increment, negative value to decrement
     */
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
                PIDF_LAUNCH.targetVelocityDegSec = Math.max(100.0, Math.min(1500.0, PIDF_LAUNCH.targetVelocityDegSec + step));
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

        pushToDashboardConfig();
    }

    /**
     * Configures the catapult for a Velocity-PIDF launch sequence.
     * Sets target angle to {@link #LAUNCH_ANGLE_DEGREES}, activates launch PIDF settings,
     * and resets launch timers and error accumulators.
     */
    public void setLaunchConfig() {
        syncDashboardConfig();
        this.targetAngleDegrees = LAUNCH_ANGLE_DEGREES;
        this.activeConfig = PIDF_LAUNCH;
        this.currentMode = Mode.LAUNCHING;
        currentLaunchPeakVelocity = 0.0;
        smoothedVelocityDegPerSec = 0.0;

        integralSum = 0.0;
        lastError = 0.0;
        lastVelError = 0.0;
        lastPTerm = 0.0;
        lastDTerm = 0.0;
        lastFTerm = 0.0;
        pidfTimer.reset();
        commandTimer.reset();
    }

    /**
     * Configures Position-PIDF for returning the catapult back down to home rest position.
     * Sets target angle to {@link #REST_ANGLE_DEGREES}, activates return PIDF settings,
     * and resets timers and integral sum accumulators.
     */
    public void setReturnConfig() {
        syncDashboardConfig();
        this.targetAngleDegrees = REST_ANGLE_DEGREES;
        this.activeConfig = PIDF_RETURN;
        this.currentMode = Mode.RETRACTING;
        integralSum = 0.0;
        lastError = 0.0;
        lastPTerm = 0.0;
        lastDTerm = 0.0;
        lastFTerm = 0.0;
        pidfTimer.reset();
        commandTimer.reset();
    }

    /**
     * Gets the current operational mode of the catapult subsystem.
     *
     * @return Current {@link Mode} (LAUNCHING, RETRACTING, or HOLD)
     */
    public Mode getCurrentMode() {
        return currentMode;
    }

    /**
     * Converts arm angle degrees to equivalent motor encoder tick count.
     *
     * @param degrees Arm angle in degrees
     * @return Equivalent encoder ticks based on {@link #TICKS_PER_REV}
     */
    public static double degreesToTicks(double degrees) {
        return (TICKS_PER_REV * degrees) / 360.0;
    }

    /**
     * Converts motor encoder tick count to equivalent arm angle in degrees.
     *
     * @param ticks Motor encoder ticks
     * @return Equivalent arm angle in degrees
     */
    public static double ticksToDegrees(double ticks) {
        return (360.0 * ticks) / TICKS_PER_REV;
    }

    /**
     * Calculates and returns current average catapult arm angle in degrees.
     *
     * @return Catapult arm position angle in degrees (0.0° at home position)
     */
    public double getCurrentAngleDegrees() {
        if (leftCatapult == null) return 0.0;
        double currentTicks = -leftCatapult.getCurrentPosition(); // Negated so upward movement reads as positive degrees
        return ticksToDegrees(currentTicks);
    }

    /**
     * Calculates and returns current arm angular velocity in degrees per second.
     *
     * @return Angular velocity magnitude in deg/sec
     */
    public double getCurrentVelocityDegPerSec() {
        if (leftCatapult == null) return 0.0;
        double ticksPerSec = leftCatapult.getVelocity();
        return Math.abs(ticksToDegrees(ticksPerSec));
    }

    /**
     * Checks if the catapult arm is currently within specified tolerance of the target angle.
     *
     * @param toleranceDegrees Acceptable angle error margin in degrees
     * @return True if within tolerance, false otherwise
     */
    public boolean isAtTargetAngle(double toleranceDegrees) {
        return Math.abs(targetAngleDegrees - getCurrentAngleDegrees()) <= toleranceDegrees;
    }

    /**
     * Periodic catapult update loop. Must be called repeatedly (e.g., in OpMode loop):
     * <ul>
     *     <li><b>LAUNCHING:</b> Runs Velocity-PIDF loop with gravity feedforward compensation.
     *         Transitions automatically to {@link Mode#RETRACTING} when reaching launch target
     *         angle or safety timeout (300 ms).</li>
     *     <li><b>RETRACTING:</b> Runs Position-PIDF return control loop.
     *         Transitions automatically to {@link Mode#HOLD} when reaching home position (<= 2°)
     *         or safety timeout (2000 ms).</li>
     *     <li><b>HOLD:</b> Stops motor powers at rest.</li>
     * </ul>
     */
    public void update() {
        if (leftCatapult == null || rightCatapult == null) return;

        syncDashboardConfig();
        double currentAngle = getCurrentAngleDegrees();

        if (currentMode == Mode.LAUNCHING) {
            double currentVel = getCurrentVelocityDegPerSec();
            // Apply Exponential Moving Average filter (alpha=0.6) to reject encoder hardware sampling noise spikes
            smoothedVelocityDegPerSec = (smoothedVelocityDegPerSec == 0.0)
                    ? currentVel
                    : (0.6 * currentVel + 0.4 * smoothedVelocityDegPerSec);
            currentLaunchPeakVelocity = Math.max(currentLaunchPeakVelocity, smoothedVelocityDegPerSec);

            if (currentAngle >= targetAngleDegrees || commandTimer.milliseconds() > 300) {
                previousLaunchVelocity = currentLaunchPeakVelocity;
                setReturnConfig();
                return;
            }

            double dt = pidfTimer.seconds();
            pidfTimer.reset();
            if (dt <= 0.0 || dt > 0.2) dt = 0.02;

            double velError = activeConfig.targetVelocityDegSec - currentVel;

            lastPTerm = activeConfig.kV * velError;
            double velDerivative = (velError - lastVelError) / dt;
            lastVelError = velError;
            lastDTerm = activeConfig.kD * velDerivative;
            lastFTerm = activeConfig.kF * Math.cos(Math.toRadians(currentAngle));

            double power = -(lastPTerm + lastDTerm + lastFTerm);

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
            lastPTerm = activeConfig.kV * error;

            integralSum += error * dt;
            integralSum = Math.max(-200.0, Math.min(200.0, integralSum));
            double iTerm = activeConfig.kI * integralSum;

            lastDTerm = activeConfig.kD * ((error - lastError) / dt);
            lastError = error;

            lastFTerm = activeConfig.kF * Math.cos(Math.toRadians(currentAngle));

            double power = lastPTerm + iTerm + lastDTerm + lastFTerm;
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

    /**
     * Immediately cuts power (0.0) to both catapult motors.
     */
    public void stop() {
        if (leftCatapult != null && rightCatapult != null) {
            leftCatapult.setPower(0.0);
            rightCatapult.setPower(0.0);
        }
    }

    /**
     * Streams telemetry data packets directly to FTC Dashboard for real-time graph plotting.
     * <p>
     * Plotted curves include:
     * <ul>
     *     <li>Velocity vs Target Velocity (deg/sec)</li>
     *     <li>Arm Angle vs Target Angle (degrees)</li>
     *     <li>Motor Power (Left / Right)</li>
     *     <li>PID Term Breakdown (P, D, F Gravity)</li>
     *     <li>Peak Launch Velocity achieved</li>
     * </ul>
     */
    public void sendDashboardTelemetry() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard == null) return;

        TelemetryPacket packet = new TelemetryPacket();
        double currentAngle = getCurrentAngleDegrees();
        double currentVel = getCurrentVelocityDegPerSec();

        // 1. Core Launch Motion Graphs
        packet.put("Catapult/Angle (deg)", currentAngle);
        packet.put("Catapult/Target Angle (deg)", targetAngleDegrees);
        packet.put("Catapult/Velocity (deg_s)", currentVel);
        packet.put("Catapult/Target Velocity (deg_s)", activeConfig.targetVelocityDegSec);

        // Display current active launch peak during LAUNCHING/RETRACTING, or 0 when idling at home in HOLD mode
        double peakDisplayVel = (currentMode == Mode.HOLD) ? 0.0 : currentLaunchPeakVelocity;
        packet.put("Catapult/Peak Velocity (deg_s)", peakDisplayVel);

        // 2. Motor Power Graphs
        if (leftCatapult != null && rightCatapult != null) {
            packet.put("Catapult/Power Left", leftCatapult.getPower());
            packet.put("Catapult/Power Right", rightCatapult.getPower());
        }

        // 3. Controller Term Decomposition Graphs
        packet.put("Catapult/PID_P_Term", lastPTerm);
        packet.put("Catapult/PID_D_Term", lastDTerm);
        packet.put("Catapult/PID_F_Gravity", lastFTerm);

        // 4. Mode Status (0=LAUNCHING, 1=RETRACTING, 2=HOLD)
        packet.put("Catapult/Mode Index", currentMode.ordinal());

        // 5. Field Canvas Visualization
        drawCatapultCanvasOverlay(packet.fieldOverlay(), currentAngle);

        dashboard.sendTelemetryPacket(packet);
    }

    /**
     * Draws a visual 2D graphic of the catapult arm position and release target on the FTC Dashboard field canvas.
     *
     * @param canvas       FTC Dashboard Canvas overlay renderer
     * @param currentAngle Current catapult arm angle in degrees
     */
    private void drawCatapultCanvasOverlay(Canvas canvas, double currentAngle) {
        double armLengthInches = 12.0;
        double startX = -60.0;
        double startY = -60.0;

        // Draw rest position baseline (0 degrees)
        canvas.setStrokeWidth(1);
        canvas.setStroke("gray");
        canvas.strokeLine(startX, startY, startX + armLengthInches, startY);

        // Draw release target line (70 degrees)
        double targetRad = Math.toRadians(LAUNCH_ANGLE_DEGREES);
        canvas.setStroke("red");
        canvas.strokeLine(startX, startY, startX + armLengthInches * Math.cos(targetRad), startY + armLengthInches * Math.sin(targetRad));

        // Draw active catapult arm position
        double currentRad = Math.toRadians(currentAngle);
        canvas.setStroke("green");
        canvas.setStrokeWidth(3);
        canvas.strokeLine(startX, startY, startX + armLengthInches * Math.cos(currentRad), startY + armLengthInches * Math.sin(currentRad));
    }

    /**
     * Outputs diagnostic telemetry onto Driver Station for monitoring catapult state,
     * motor powers, arm position, velocities, and current tuning configuration.
     *
     * @param telemetry FTC Telemetry instance to append diagnostic output to
     */
    public void addTelemetry(Telemetry telemetry) {
        if (leftCatapult == null) {
            telemetry.addData("Catapult", "NOT CONFIGURED");
            return;
        }

        telemetry.addData("Catapult Mode / Angle", "%s | Current: %.1f° / Target: %.1f°",
                currentMode.name(), getCurrentAngleDegrees(), targetAngleDegrees);
        double displayedTargetVel = (currentMode == Mode.RETRACTING)
                ? PIDF_RETURN.targetVelocityDegSec
                : PIDF_LAUNCH.targetVelocityDegSec;
        telemetry.addData("Catapult Velocity (Current / Target)", "%.1f°/s / %.1f°/s",
                getCurrentVelocityDegPerSec(), displayedTargetVel);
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
     * Creates an Ivy {@link Command} to execute a full catapult launch stroke.
     * <p>
     * Initializes launch Velocity-PIDF configuration and blocks command progression
     * until the catapult enters {@link Mode#HOLD} state or the 700 ms safety timeout elapses.
     *
     * @return Sequential Ivy Command executing a complete launch sequence
     */
    public Command launchCommand() {
        return sequential(
                instant(this::setLaunchConfig),
                waitUntil(() -> currentMode == Mode.HOLD || commandTimer.milliseconds() > 700)
        );
    }

    /**
     * Overloaded helper method for launching with specified ball count (for backward compatibility).
     *
     * @param ballCount Number of balls targeted for launch (ignored in unified launch config)
     * @return Sequential Ivy Command executing a launch sequence via {@link #launchCommand()}
     */
    public Command launchCommand(int ballCount) {
        return launchCommand();
    }

    /**
     * Creates an Ivy {@link Command} to retract the catapult back to home position (0°).
     * <p>
     * Initializes position return PIDF configuration and blocks until the catapult enters
     * {@link Mode#HOLD} state or the 500 ms safety timeout elapses.
     *
     * @return Sequential Ivy Command executing a retraction sequence
     */
    public Command retractToHomeCommand() {
        return sequential(
                instant(this::setReturnConfig),
                waitUntil(() -> currentMode == Mode.HOLD || commandTimer.milliseconds() > 500)
        );
    }
}

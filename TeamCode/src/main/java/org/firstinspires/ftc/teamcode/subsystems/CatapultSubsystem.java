package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * CatapultSubsystem for Everybot dual-motor catapult launcher using PIDF position control,
 * variable ball-count gain tuning, and Ivy Command orchestration.
 */
public class CatapultSubsystem {

    private DcMotorEx leftCatapult = null;
    private DcMotorEx rightCatapult = null;

    // Encoder ticks per revolution for GoBILDA 223 RPM Motor (5203 Series)
    public static final double TICKS_PER_REV = 751.8;

    // Target angle constants (in degrees)
    public static double REST_ANGLE_DEGREES   = 0.0;
    public static double LAUNCH_ANGLE_DEGREES = 70.0; // Tunable target launch release angle

    // PIDF Configuration per Ball Count
    public static class BallPidfConfig {
        public double kP;
        public double kI;
        public double kD;
        public double kF;        // Cosine feedforward gain for arm gravity
        public double maxPower;  // Maximum power cap

        public BallPidfConfig(double kP, double kI, double kD, double kF, double maxPower) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
            this.maxPower = maxPower;
        }
    }

    // Preset PIDF parameters tuned for 1, 2, 3, or 4 ball payloads
    // More balls = higher mass = higher kP & feedforward to maintain launch velocity
    public static BallPidfConfig PIDF_1_BALL = new BallPidfConfig(0.025, 0.0001, 0.0010, 0.05, 0.85);
    public static BallPidfConfig PIDF_2_BALL = new BallPidfConfig(0.030, 0.0001, 0.0010, 0.06, 0.89);
    public static BallPidfConfig PIDF_3_BALL = new BallPidfConfig(0.038, 0.0002, 0.0015, 0.08, 0.96);
    public static BallPidfConfig PIDF_4_BALL = new BallPidfConfig(0.048, 0.0002, 0.0015, 0.10, 1.00);

    // Return PIDF configuration (gentler return to home against hard stop)
    public static BallPidfConfig PIDF_RETURN = new BallPidfConfig(0.015, 0.0, 0.0005, 0.0, 0.60);

    // Controller State
    private double targetAngleDegrees = REST_ANGLE_DEGREES;
    private BallPidfConfig activeConfig = PIDF_RETURN;
    private int selectedBallCount = 1;

    private double integralSum = 0.0;
    private double lastError = 0.0;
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

    /**
     * Sets target launch angle and selects the variable PIDF configuration based on ball count.
     *
     * @param ballCount Number of balls being launched (1, 2, 3, or 4).
     * @param angleDeg  Target launch angle in degrees.
     */
    public void setLaunchConfig(int ballCount, double angleDeg) {
        this.selectedBallCount = Math.max(1, Math.min(4, ballCount));
        this.targetAngleDegrees = angleDeg;

        switch (this.selectedBallCount) {
            case 1:  activeConfig = PIDF_1_BALL; break;
            case 2:  activeConfig = PIDF_2_BALL; break;
            case 3:  activeConfig = PIDF_3_BALL; break;
            case 4:
            default: activeConfig = PIDF_4_BALL; break;
        }

        integralSum = 0.0;
        lastError = 0.0;
        pidfTimer.reset();
        commandTimer.reset();
    }

    /**
     * Configures PIDF for returning the catapult back down to home position.
     */
    public void setReturnConfig() {
        this.targetAngleDegrees = REST_ANGLE_DEGREES;
        this.activeConfig = PIDF_RETURN;
        integralSum = 0.0;
        lastError = 0.0;
        pidfTimer.reset();
        commandTimer.reset();
    }

    /**
     * Converts angle in degrees to encoder ticks.
     */
    public static double degreesToTicks(double degrees) {
        return (TICKS_PER_REV * degrees) / 360.0;
    }

    /**
     * Converts encoder ticks to angle in degrees.
     */
    public static double ticksToDegrees(double ticks) {
        return (360.0 * ticks) / TICKS_PER_REV;
    }

    /**
     * Returns current average catapult arm angle in degrees.
     */
    public double getCurrentAngleDegrees() {
        if (leftCatapult == null) return 0.0;
        double currentTicks = leftCatapult.getCurrentPosition();
        return ticksToDegrees(currentTicks);
    }

    /**
     * Returns true if catapult arm is within target angle tolerance.
     */
    public boolean isAtTargetAngle(double toleranceDegrees) {
        return Math.abs(targetAngleDegrees - getCurrentAngleDegrees()) <= toleranceDegrees;
    }

    /**
     * Periodic PIDF update method to calculate motor power and drive position.
     */
    public void update() {
        if (leftCatapult == null || rightCatapult == null) return;

        double dt = pidfTimer.seconds();
        pidfTimer.reset();
        if (dt <= 0.0 || dt > 0.2) dt = 0.02; // Safeguard against timer jumps

        double currentAngle = getCurrentAngleDegrees();
        double error = targetAngleDegrees - currentAngle;

        // Proportional
        double pTerm = activeConfig.kP * error;

        // Integral with anti-windup clamping
        integralSum += error * dt;
        integralSum = Math.max(-200.0, Math.min(200.0, integralSum));
        double iTerm = activeConfig.kI * integralSum;

        // Derivative
        double dTerm = activeConfig.kD * ((error - lastError) / dt);
        lastError = error;

        // Cosine feedforward for arm gravity compensation
        double fTerm = activeConfig.kF * Math.cos(Math.toRadians(currentAngle));

        // Total power output clamped to active maxPower
        double power = pTerm + iTerm + dTerm + fTerm;
        power = Math.max(-activeConfig.maxPower, Math.min(activeConfig.maxPower, power));

        leftCatapult.setPower(power);
        rightCatapult.setPower(power);
    }

    public void stop() {
        if (leftCatapult != null && rightCatapult != null) {
            leftCatapult.setPower(0.0);
            rightCatapult.setPower(0.0);
        }
    }

    /**
     * Outputs diagnostic telemetry on Driver Station for PIDF catapult tuning.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (leftCatapult == null) {
            telemetry.addData("Catapult", "NOT CONFIGURED");
            return;
        }

        telemetry.addData("Catapult Ball Count Mode", "%d Ball(s) [kP: %.4f, MaxP: %.2f]",
                selectedBallCount, activeConfig.kP, activeConfig.maxPower);
        telemetry.addData("Catapult Angle (Current / Target)", "%.1f° / %.1f°",
                getCurrentAngleDegrees(), targetAngleDegrees);
        telemetry.addData("Catapult Motor Power", "L: %.2f | R: %.2f",
                leftCatapult.getPower(), rightCatapult.getPower());
        telemetry.addData("At Target Position", isAtTargetAngle(5.0) ? "YES" : "NO");
    }

    // =========================================================================
    // IVY COMMANDS
    // =========================================================================

    /**
     * Ivy Command to execute a complete catapult launch for a given ball count (1-4).
     * Automatically moves to target launch angle with variable PIDF, waits for launch,
     * returns to rest position, and holds.
     *
     * @param ballCount Number of balls being launched (1..4).
     */
    public Command launchCommand(int ballCount) {
        return sequential(
                instant(() -> setLaunchConfig(ballCount, LAUNCH_ANGLE_DEGREES)),
                waitUntil(() -> isAtTargetAngle(5.0) || commandTimer.milliseconds() > 300),
                instant(this::setReturnConfig),
                waitUntil(() -> isAtTargetAngle(5.0) || commandTimer.milliseconds() > 400),
                instant(this::stop)
        );
    }

    /**
     * Ivy Command to reset catapult back to home position (0°).
     */
    public Command retractToHomeCommand() {
        return sequential(
                instant(this::setReturnConfig),
                waitUntil(() -> isAtTargetAngle(5.0) || commandTimer.milliseconds() > 400),
                instant(this::stop)
        );
    }
}

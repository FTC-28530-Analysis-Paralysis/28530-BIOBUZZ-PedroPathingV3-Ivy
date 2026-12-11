package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Subsystem for Everybot dual-servo Flower Arm / Ramp mechanism with Ivy Commands.
 * Provides independent left and right servo positions with safety clamping to prevent
 * mechanical binding when lowering the arm all the way down.
 */
public class FlowerArmSubsystem {

    private Servo leftFlowerRamp = null;
    private Servo rightFlowerRamp = null;

    // Default Servo Position Constants (0.0 to 1.0 range)
    // Left Servo: Up = 0.88, Mid = 0.70, Down = 0.52 (Tunable)
    // Right Servo: Up = 0.11, Mid = 0.30, Down = 0.48 (Tunable)
    public static double LEFT_UP_POS   = 0.88;
    public static double LEFT_MID_POS  = 0.70;
    public static double LEFT_DOWN_POS = 0.52; // Slightly higher than 0.50 to prevent hard stop binding

    public static double RIGHT_UP_POS   = 0.11;
    public static double RIGHT_MID_POS  = 0.30;
    public static double RIGHT_DOWN_POS = 0.48; // Matched position for right servo

    public enum ArmPosition {
        UP("UP (Home)"),
        DOWN("DOWN (Ground Intake)"),
        MID("MID (Nectar Filter)");

        private final String description;
        ArmPosition(String description) { this.description = description; }
        public String getDescription() { return description; }
    }

    private ArmPosition currentPosition = ArmPosition.UP;

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        try {
            leftFlowerRamp  = hardwareMap.get(Servo.class, "left_servo");
            rightFlowerRamp = hardwareMap.get(Servo.class, "right_servo");
            setUp();
        } catch (Exception e) {
            if (telemetry != null) {
                telemetry.addLine("FlowerArm Hardware Unconfigured (left_servo / right_servo)");
            }
        }
    }

    /**
     * Positions arm UP (Start/Home position).
     */
    public void setUp() {
        if (leftFlowerRamp != null && rightFlowerRamp != null) {
            leftFlowerRamp.setPosition(clamp(LEFT_UP_POS));
            rightFlowerRamp.setPosition(clamp(RIGHT_UP_POS));
            currentPosition = ArmPosition.UP;
        }
    }

    /**
     * Positions arm DOWN (Full travel position to floor).
     */
    public void setDown() {
        if (leftFlowerRamp != null && rightFlowerRamp != null) {
            leftFlowerRamp.setPosition(clamp(LEFT_DOWN_POS));
            rightFlowerRamp.setPosition(clamp(RIGHT_DOWN_POS));
            currentPosition = ArmPosition.DOWN;
        }
    }

    /**
     * Positions arm MID (Filter position).
     */
    public void setMid() {
        if (leftFlowerRamp != null && rightFlowerRamp != null) {
            leftFlowerRamp.setPosition(clamp(LEFT_MID_POS));
            rightFlowerRamp.setPosition(clamp(RIGHT_MID_POS));
            currentPosition = ArmPosition.MID;
        }
    }

    /**
     * Allows adjusting the DOWN position target slightly further down or up to tune ground clearance.
     *
     * @param delta Position adjustment (-0.05 to +0.05).
     */
    public void adjustDownPosition(double delta) {
        LEFT_DOWN_POS  = clamp(LEFT_DOWN_POS - delta);
        RIGHT_DOWN_POS = clamp(RIGHT_DOWN_POS + delta);
        if (currentPosition == ArmPosition.DOWN) {
            setDown();
        }
    }

    private static double clamp(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }

    public ArmPosition getCurrentPosition() {
        return currentPosition;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (leftFlowerRamp == null) {
            telemetry.addData("Flower Arm", "NOT CONFIGURED");
            return;
        }
        telemetry.addData("Flower Arm Position", currentPosition.getDescription());
        telemetry.addData("Flower Servo Target (L/R)", "%.2f / %.2f",
                leftFlowerRamp.getPosition(), rightFlowerRamp.getPosition());
    }

    // =========================================================================
    // IVY COMMANDS
    // =========================================================================

    public Command upCommand() {
        return instant(this::setUp);
    }

    public Command downCommand() {
        return instant(this::setDown);
    }

    public Command midCommand() {
        return instant(this::setMid);
    }
}

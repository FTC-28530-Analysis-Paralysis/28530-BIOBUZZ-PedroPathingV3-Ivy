package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class KickerServo {
    private Servo kickerServo;

    // Define the servo positions. These can be tuned on the robot.
    public static final double OPEN_POSITION = 0.27;
    public static final double CLOSED_POSITION = 1.0;

    public enum KickerPosition {
        Open,   // It opens the kicker
        Closed  // It closes the kicker
    }

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        try {
            kickerServo = hardwareMap.get(Servo.class, "kicker");
            kickerServo.setPosition(CLOSED_POSITION);
        } catch (Exception e) {
            // Hardware unconfigured
            if (telemetry != null) {
                telemetry.addLine("Kicker Servo Hardware not configured");
            }
        }
    }

    /**
     * Sets the kicker servo to the specified position.
     * @param position The target position (Open or Closed).
     */
    public void setPosition(KickerPosition position) {
        if (kickerServo != null) {
            if (position == KickerPosition.Open) {
                kickerServo.setPosition(OPEN_POSITION);
            } else {
                kickerServo.setPosition(CLOSED_POSITION);
            }
        }
    }

    public Command Open() {
        return instant(() -> setPosition(KickerServo.KickerPosition.Open));
    }

    public Command Wiggle(double totalDurationSeconds) {
        double pulseDuration = 0.2; // Duration of each burst pulse in seconds
        int pulseCount = Math.max(1, (int) Math.ceil(totalDurationSeconds / pulseDuration));

        Command[] pulses = new Command[pulseCount];
        for (int i = 0; i < pulseCount; i++) {
            pulses[i] = sequential(
                    Open(),
                    waitMs(pulseDuration * 1000.0),
                    Close(),
                    waitMs(pulseDuration * 1000.0)
            );
        }

        return sequential(
                sequential(pulses)
        );
    }

    public Command Close() {
        return instant(() -> setPosition(KickerServo.KickerPosition.Closed));
    }
}

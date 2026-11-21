package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class KickerServo {
    private Servo kickerServo;

    // Define the servo positions for each track. These are placeholders and must be tuned.
    public static final double OPEN_POSITION = 0.0;
    public static final double CLOSED_POSITION = 1.0;

    public enum KickerPosition {
        Open,  // It opens the kicker
        Closed  // It closes the kicker
    }

    KickerPosition kickerPosition = KickerPosition.Closed;

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        try {
            kickerServo = hardwareMap.get(Servo.class, "kicker");
        } catch (Exception e) {
            // Hardware unconfigured
            if (telemetry != null) {
                telemetry.addLine("Kicker Servo Hardware not configured");
            }
        }
    }

    /**
     * Sets the diverter gate to the specified position.
     * @param position The target position (Open or Closed).
     */
    private void setPosition(KickerPosition position) {
        if (kickerServo != null) {
            if (position == KickerPosition.Open) {
                kickerServo.setPosition(OPEN_POSITION);
            } else {
                kickerServo.setPosition(CLOSED_POSITION);
            }
        }
    }

    public Command Open() {
        return instant(() -> setPosition(KickerPosition.Open));
    }

    public Command Close() {
        return instant(() -> setPosition(KickerPosition.Closed));
    }
}

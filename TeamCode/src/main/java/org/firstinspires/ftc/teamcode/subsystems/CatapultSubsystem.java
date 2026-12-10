package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.*;

import static java.lang.Math.abs;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.BooleanSupplier;

/**
 * Subsystem for flywheel launcher mechanism with Ivy Commands using velocity control.
 */
public class CatapultSubsystem {
    private DcMotorEx leftCatapult = null;
    private DcMotorEx rightCatapult = null;

    public static int STARTING_ANGLE_DEGREES =  0; // TODO: tune this

    public static int LAUNCH_ANGLE_DEGREES = 70; // Gobilda 223rpm motor TPR 751.8 * 70 / 360 TODO: tune this

    public void init(HardwareMap hardwareMap, Telemetry telemetry) {
        try {
            leftCatapult = hardwareMap.get(DcMotorEx.class, "leftCatapult");
            rightCatapult = hardwareMap.get(DcMotorEx.class, "rightCatapult");
            leftCatapult.setDirection(DcMotor.Direction.FORWARD);
            rightCatapult.setDirection(DcMotor.Direction.REVERSE);
            leftCatapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightCatapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            // Hardware unconfigured
            if (telemetry != null) {
                telemetry.addLine("Launcher Hardware not configured");
            }
        }
    }

   public void setPosition (int targetPosition){
        leftCatapult.setTargetPosition((int) (751.8 * targetPosition / 360));
        rightCatapult.setTargetPosition((int) (751.8 * targetPosition / 360));
   }

   public void launch(){

   }

//    public void addTelemetry(Telemetry telemetry) {
//        telemetry.addData("Launcher Target Position", targetSpeed);
//        if (leftCatapult != null && rightCatapult != null) {
//            telemetry.addData("Launcher Actual Position (L/R)", "%.1f / %.1f",
//                    leftCatapult.getVelocity(), rightCatapult.getVelocity());
//            telemetry.addData("Flywheel Target Ready", isAtTargetSpeed() ? "YES" : "NO");
//        }
//    }
//
//    // Ivy Commands
//    public Command launchCommand() {
//        setPosition(LAUNCH_ANGLE_DEGREES);
//
//        // Calculate target encoder ticks based on the 751.8 TPR motor specification
//        int targetTicks = (int) (751.8 * LAUNCH_ANGLE_DEGREES / 360);
//
//        // Wrap the condition in a lambda () -> ... to pass as a BooleanSupplier
//        return waitUntil(() -> abs(leftCatapult.getCurrentPosition() - targetTicks) < 10);
//    }
//
//    public Command stopCommand() {
//        return instant(this::stop);
//    }
}

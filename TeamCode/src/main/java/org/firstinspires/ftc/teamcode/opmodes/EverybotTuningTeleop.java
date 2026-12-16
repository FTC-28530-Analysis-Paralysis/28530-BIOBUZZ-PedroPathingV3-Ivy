package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.GameState;
import org.firstinspires.ftc.teamcode.subsystems.CatapultSubsystem;

/**
 * Practice & Tuning TeleOp OpMode for Everybot extending competition TeleOp.
 * Provides live gamepad2 parameter selection and tuning for unified Catapult Velocity-PIDF
 * parameters (kV, kD, kF, Target Velocity, Launch Max Power, Return kP/kD/Max Power) and Flower Arm position nudging.
 */
@TeleOp(name = "Everybot Tuning & Practice TeleOp", group = "02 Tuning")
public class EverybotTuningTeleop extends EverybotPP3IvyTeleop {

    private CatapultSubsystem.TuneParameter activeParameter = CatapultSubsystem.TuneParameter.LAUNCH_KV;

    @Override
    public void loop() {
        handleDriveControls();
        handleMechanismControls();
        handleGamepad2TuningControls();

        robot.catapult.update();
        follower.update();
        Scheduler.execute();

        // Extended Tuning Telemetry
        telemetry.addLine("=== EVERYBOT TUNING TELEOP ===");
        telemetry.addData("Alliance", GameState.alliance.getName());
        telemetry.addData("Drive Mode [Start]", driverAssist.getMode().getName());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Robot Pose", "X: %.1f | Y: %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addLine("--------------------------------");
        telemetry.addData("[G2 Selected Parameter]", "%s (Step: ±%.4f)",
                activeParameter.getLabel(), activeParameter.getStep());
        telemetry.addLine("G2 Controls: [DPad Up/Dn] Cycle Parameter | [DPad L/R] Adjust Value");
        telemetry.addLine("G2 Controls: [RT] Test Launch | [LT] Retract Catapult | [LB/RB] Nudge Flower Arm");
        telemetry.addLine("--------------------------------");
        robot.catapult.addTelemetry(telemetry);
        robot.flowerArm.addTelemetry(telemetry);
    }

    private void handleGamepad2TuningControls() {
        // D-Pad Up / Down cycles through tuneable parameters
        if (gamepad2.dpadUpWasPressed()) {
            CatapultSubsystem.TuneParameter[] params = CatapultSubsystem.TuneParameter.values();
            int nextIdx = (activeParameter.ordinal() + 1) % params.length;
            activeParameter = params[nextIdx];
        } else if (gamepad2.dpadDownWasPressed()) {
            CatapultSubsystem.TuneParameter[] params = CatapultSubsystem.TuneParameter.values();
            int prevIdx = (activeParameter.ordinal() - 1 + params.length) % params.length;
            activeParameter = params[prevIdx];
        }

        // D-Pad Right / Left adjusts the active parameter value
        if (gamepad2.dpadRightWasPressed()) {
            robot.catapult.adjustParameter(activeParameter, +1.0);
        } else if (gamepad2.dpadLeftWasPressed()) {
            robot.catapult.adjustParameter(activeParameter, -1.0);
        }

        // Right Trigger launches catapult to test Velocity-PIDF settings
        if (gamepad2.rightTriggerWasPressed() || gamepad2.rightBumperWasPressed()) {
            Scheduler.schedule(robot.catapult.launchCommand());
        }

        // Left Trigger retracts catapult
        if (gamepad2.leftTriggerWasPressed()) {
            Scheduler.schedule(robot.catapult.retractToHomeCommand());
        }

        // Left Bumper nudges Flower Arm position UP (+0.02)
        if (gamepad2.leftBumperWasPressed()) {
            robot.flowerArm.adjustFlowerPosition(+0.02);
        }

        // Right Bumper nudges Flower Arm position DOWN (-0.02)
        if (gamepad2.rightBumperWasPressed()) {
            robot.flowerArm.adjustFlowerPosition(-0.02);
        }
    }
}

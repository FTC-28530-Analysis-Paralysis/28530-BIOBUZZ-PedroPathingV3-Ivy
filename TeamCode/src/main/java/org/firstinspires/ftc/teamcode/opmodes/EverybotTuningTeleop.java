package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.GameState;
import org.firstinspires.ftc.teamcode.subsystems.CatapultSubsystem;

/*
 * ============================================================================
 * CATAPULT PIDF TUNING GUIDE
 * ============================================================================
 *
 * HOW THE CONTROLLERS WORK (see CatapultSubsystem):
 *   1. Launch Stroke (Mode.LAUNCHING -> Velocity-PIDF + Gravity Feedforward):
 *      - Drives upward toward LAUNCH_ANGLE_DEGREES (70 deg) or 300 ms timeout.
 *      - Power = -(kV * velError + kD * d(velError)/dt + kF * cos(angle)),
 *        clamped to +-PIDF_LAUNCH.maxPower (with a -0.35 floor when velError > 0).
 *      - Records peak launch velocity as "Previous Launch Velocity" in telemetry,
 *        then automatically switches to Mode.RETRACTING.
 *   2. Return Stroke (Mode.RETRACTING -> Position-PIDF):
 *      - Drives back down to REST_ANGLE_DEGREES (0 deg, +/-2 deg) or 2000 ms timeout.
 *      - Power = kP * posError + kD * d(posError)/dt, clamped to +-PIDF_RETURN.maxPower.
 *        (Note: PIDF_RETURN.kV stores the return Position kP.)
 *
 * GAMEPAD 2 TUNING CONTROLS:
 *   - D-Pad Up / Down    : Cycle active TuneParameter
 *   - D-Pad Right / Left : Increase / decrease active parameter by its step size
 *   - Right Trigger      : Test launch (runs launch -> auto-retract)
 *   - Left Trigger       : Manually retract catapult to home (0 deg)
 *
 * RECOMMENDED TUNING ORDER:
 *
 *   PHASE 1: RETURN POSITION-PIDF (tune this first so the arm resets reliably)
 *     1. RETURN_MAX_POWER (0.10 - 1.00, step 0.02):
 *        Set high enough to pull against all rubber bands (up to 1.00 if heavily banded).
 *     2. RETURN_KP (0.001 - 0.200, step 0.002):
 *        Increase if the arm stalls before reaching 0 deg or times out at 2000 ms.
 *        Decrease if it accelerates too aggressively into the hard stop.
 *     3. RETURN_KD (0.0001 - 0.020, step 0.0002):
 *        Increase slightly to damp bounce or soften impact against the hard stop.
 *
 *   PHASE 2: LAUNCH VELOCITY-PIDF (tune with the game piece payload you intend to shoot)
 *     1. LAUNCH_MAX_POWER (0.10 - 1.00, step 0.02):
 *        Usually keep near 0.95 - 1.00 so the motors have full authority; only lower
 *        if you intentionally want to cap peak shot power.
 *     2. LAUNCH_KF (0.00 - 0.30, step 0.01):
 *        Gravity feedforward (kF * cos(angle)). Gives an immediate baseline boost at
 *        the start of the swing to overcome arm/payload weight.
 *     3. TARGET_VELOCITY (100 - 1000 deg/s, step 15.0):
 *        Sets the desired release speed. Fire test shots and compare "Previous Launch
 *        Velocity" in telemetry against TargetVel:
 *        - If Previous Launch Velocity is consistently below TargetVel at full power,
 *          TargetVel is above what the motors/bands can physically reach (lower TargetVel
 *          or add/adjust bands).
 *     4. LAUNCH_KV (0.0001 - 0.050, step 0.0005):
 *        Velocity proportional gain. Increase if Previous Launch Velocity lags behind
 *        TargetVel without saturating MaxP; decrease if the shot feels jerky/overshoots.
 *     5. LAUNCH_KD (0.0001 - 0.020, step 0.0002):
 *        Velocity derivative damping. Smooths out acceleration spikes and oscillation.
 *
 *   PHASE 3: SAVE YOUR TUNED VALUES
 *     - Live adjustments only persist in memory for the current OpMode run.
 *     - Copy the final Launch (kV, kD, kF, TargetVel, MaxP) and Return (kP, kD, MaxP)
 *       values from Driver Station telemetry into PIDF_LAUNCH and PIDF_RETURN in
 *       CatapultSubsystem.java.
 * ============================================================================
 */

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

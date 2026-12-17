package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.GameState;
import org.firstinspires.ftc.teamcode.subsystems.CatapultSubsystem;

/*
 * ============================================================================
 * CATAPULT PIDF TUNING & FTC DASHBOARD VISUALIZATION GUIDE
 * ============================================================================
 *
 * FTC DASHBOARD ACCESS:
 *   1. Connect laptop/phone Wi-Fi to the Robot Controller Wi-Fi network:
 *      - Control Hub: "DIRECT-xx-RC" or team Wi-Fi (Password on bottom of hub)
 *   2. Open a web browser and navigate to:
 *      - http://192.168.43.1:8080/dash  (Standard REV Control / Expansion Hub)
 *      - http://192.168.49.1:8080/dash  (Android Phone RC)
 *   3. Open the "Graph" tab to view real-time plotted launch curves:
 *      - Catapult/Velocity (deg_s) vs Target Velocity
 *      - Catapult/Angle (deg) vs Target Angle (70°)
 *      - Catapult/Power (Left & Right)
 *      - Catapult/PID_P_Term, PID_D_Term, PID_F_Gravity
 *   4. Open the "Config" panel on the right sidebar to edit CatapultSubsystem values
 *      live in real-time (LAUNCH_KV, LAUNCH_KD, LAUNCH_KF, TARGET_VELOCITY, etc.)!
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
 *
 * GAMEPAD 2 TUNING CONTROLS:
 *   - D-Pad Up / Down    : Cycle active TuneParameter
 *   - D-Pad Right / Left : Increase / decrease active parameter by its step size
 *   - Right Trigger      : Test launch (runs launch -> auto-retract)
 *   - Left Trigger       : Manually retract catapult to home (0 deg)
 * ============================================================================
 */

/**
 * Practice & Tuning TeleOp OpMode for Everybot extending competition TeleOp.
 * Integrates FTC Dashboard web interface (graphs, plots, live @Config editing)
 * alongside live gamepad2 parameter selection and tuning.
 */
@TeleOp(name = "Everybot Tuning & Practice TeleOp", group = "02 Tuning")
public class EverybotTuningTeleop extends EverybotPP3IvyTeleop {

    private CatapultSubsystem.TuneParameter activeParameter = CatapultSubsystem.TuneParameter.LAUNCH_KV;

    @Override
    public void init() {
        super.init();
        // Route telemetry to both Driver Station and FTC Dashboard
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        }
    }

    @Override
    public void init_loop() {
        super.init_loop();
        robot.catapult.syncDashboardConfig();
        telemetry.addLine("--------------------------------");
        robot.catapult.addTelemetry(telemetry);
    }

    @Override
    public void loop() {
        handleDriveControls();
        handleMechanismControls();
        handleGamepad2TuningControls();

        robot.catapult.update();
        follower.update();
        Scheduler.execute();

        // Push real-time launch plot telemetry & field canvas overlay to FTC Dashboard
        robot.catapult.sendDashboardTelemetry();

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

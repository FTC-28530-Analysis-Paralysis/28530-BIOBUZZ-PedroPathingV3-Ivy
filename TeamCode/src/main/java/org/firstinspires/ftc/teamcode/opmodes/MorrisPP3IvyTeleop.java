package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.GameState;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriverAssist;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer;

/**
 * Main TeleOp OpMode featuring:
 * 1. PedroPathing mecanum drive with DriverAssist (Field-Centric, Robot-Centric, and Hive Target Lock modes).
 * 2. Field-centric heading reset calibration button.
 * 3. Manual toggle for intake (ON / REVERSE / OFF).
 * 4. Asynchronous timed launching sequence using Ivy Command Scheduler.
 * 5. Swivel servo position control for field intake vs hive aiming.
 */
@TeleOp(name = "Morris TeleOp (PP3 + Ivy)", group = "01 Teleop")
public class MorrisPP3IvyTeleop extends OpMode {

    private Follower follower;
    private RobotContainer robot;
    private DriverAssist driverAssist;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(57, 8.5, 90);
    private boolean isIntakeRunning = false;
    private boolean isKickerOpen = false;

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(GameState.autonomousEndPose);
        follower.update();

        robot = new RobotContainer(hardwareMap, telemetry);
        driverAssist = new DriverAssist(follower);

        // Default swivel to field intake position
        robot.swivel.lookAtField();
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            GameState.alliance = (GameState.alliance == GameState.Alliance.RED)
                    ? GameState.Alliance.BLUE
                    : GameState.Alliance.RED;
        }

        telemetry.addLine("=== 28530 BIOBUZZ TELEOP CONFIGURATION ===");
        telemetry.addData("[X Button] Selected Alliance", GameState.alliance.getName());
        telemetry.addData("Start Pose (from Auto/Default)", "X: %.1f | Y: %.1f | Heading: %.1f°",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addLine("Drive Mode Default: FIELD-CENTRIC");
        telemetry.addLine("------------------------------------------");
        telemetry.addLine("Press START when ready.");
    }

    @Override
    public void start() {
        Scheduler.reset();
    }

    @Override
    public void loop() {
        handleDriveControls();
        handleMechanismControls();

        // Update PedroPathing follower and execute scheduled Ivy Commands asynchronously
        follower.update();
        Scheduler.execute();

        // Telemetry
        telemetry.addLine("=== 28530 BIOBUZZ TELEOP ===");
        telemetry.addData("Alliance", GameState.alliance.getName());
        telemetry.addData("Drive Mode [Start Button]", driverAssist.getMode().getName());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Target Hive Pose", "X: %.1f | Y: %.1f",
                driverAssist.getNearestHivePose().x(), driverAssist.getNearestHivePose().y());
        telemetry.addLine("[Back/Select Button] Reset Heading (0°)");
        telemetry.addData("Robot Pose", "X: %.1f | Y: %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Kicker ", isKickerOpen ? "Open" : "Closed");
        telemetry.addLine("--------------------------------");
        telemetry.addData("Intake Status [A / B]", isIntakeRunning ? "RUNNING" : "STOPPED");
        robot.launcher.addTelemetry(telemetry);
        telemetry.addLine("[Dpad Up/Down] Adjust Launcher Velocity");
        telemetry.addLine("[Y] Spin Up Launcher (Stay On) | [X] Stop Launcher");
        telemetry.addLine("[Right Bumper] Launch Sequence (Feeds & Keeps Running)");
    }

    private void handleDriveControls() {
        // Cycle Drive Modes: FIELD_CENTRIC -> ROBOT_CENTRIC -> FC_TARGET_LOCK -> FIELD_CENTRIC
        if (gamepad1.startWasPressed()) {
            DriverAssist.DriveMode[] modes = {
                    DriverAssist.DriveMode.ROBOT_CENTRIC,
                    DriverAssist.DriveMode.FIELD_CENTRIC,
                    DriverAssist.DriveMode.FC_TARGET_LOCK
            };
            int nextIdx = (driverAssist.getMode().ordinal() + 1) % modes.length;
            driverAssist.setMode(modes[nextIdx]);
        }

        // Reset field-centric heading calibration
        if (gamepad1.backWasPressed()) {
            follower.setPose(new Pose(follower.pose().x(), follower.pose().y(), 0));
        }

        // Update DriverAssist with joystick inputs (-Y is forward on gamepad sticks)
        driverAssist.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
    }

    private void handleMechanismControls() {
        // Toggle Intake ON / OFF
        if (gamepad1.aWasPressed()) {
            isIntakeRunning = !isIntakeRunning;
            if (isIntakeRunning) {
                robot.intake.start();
                robot.transfer.feed();
            } else {
                robot.intake.stop();
                robot.transfer.stop();
            }
        }

        if (gamepad1.dpadRightWasPressed()){
            Scheduler.schedule(robot.kickerServo.Open());
            isKickerOpen = true;
        }
        if (gamepad1.dpadLeftWasPressed()){
            Scheduler.schedule(robot.kickerServo.Close());
            isKickerOpen = false;
        }

        // Reverse Intake
        if (gamepad1.bWasPressed()) {
            isIntakeRunning = false;
            robot.intake.reverse();
            robot.transfer.reverse();
        }

        // Adjust Launcher Velocity with Dpad Up / Down
        if (gamepad1.dpadUpWasPressed()) {
            robot.launcher.increaseSpeed();
        } else if (gamepad1.dpadDownWasPressed()) {
            robot.launcher.decreaseSpeed();
        }

        // Spin Up Launcher (Stays on)
        if (gamepad1.yWasPressed()) {
            robot.launcher.spinUp();
        }

        // Stop Launcher
        if (gamepad1.xWasPressed()) {
            robot.launcher.stop();
        }

        // Trigger timed launch sequence (spins up flywheel, feeds pollen, then leaves flywheel running)
        if (gamepad1.rightBumperWasPressed()) {
            Scheduler.schedule(robot.launchSequenceCommand(1.5));
        }
    }
}

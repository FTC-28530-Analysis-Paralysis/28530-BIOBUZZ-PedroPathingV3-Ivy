package org.firstinspires.ftc.teamcode.opmodes;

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
 * Everybot Competition TeleOp OpMode featuring:
 * 1. PedroPathing mecanum drive with DriverAssist (Field-Centric, Robot-Centric, and Hive Target Lock).
 * 2. Catapult Launching: Continuous Velocity-PIDF launch with instant release and controlled return.
 * 3. Everybot Intake controls (chained to transfer rollers): Left Trigger for Intake IN, Left Bumper for Intake OUT/Reverse.
 * 4. Flower Arm Servos: D-Pad Up = Up, D-Pad Down = Ground, D-Pad Left = Mid, D-Pad Right = Flower.
 */
@TeleOp(name = "Everybot Competition TeleOp", group = "01 Teleop")
public class EverybotPP3IvyTeleop extends OpMode {

    protected Follower follower;
    protected RobotContainer robot;
    protected DriverAssist driverAssist;

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(GameState.autonomousEndPose);
        follower.update();

        robot = new RobotContainer(hardwareMap, telemetry);
        driverAssist = new DriverAssist(follower);

        // Default flower arm to UP position
        robot.flowerArm.setUp();

        telemetry.addLine("=== EVERYBOT TELEOP INITIALIZED ===");
        telemetry.addLine("Ready. Press START.");
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            GameState.alliance = (GameState.alliance == GameState.Alliance.RED)
                    ? GameState.Alliance.BLUE
                    : GameState.Alliance.RED;
        }

        telemetry.addLine("=== EVERYBOT TELEOP CONFIGURATION ===");
        telemetry.addData("[X Button] Alliance", GameState.alliance.getName());
        telemetry.addData("Start Pose", "X: %.1f | Y: %.1f | Heading: %.1f°",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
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

        // Update Catapult PIDF controller loop
        robot.catapult.update();

        // Update PedroPathing follower and execute scheduled Ivy Commands asynchronously
        follower.update();
        Scheduler.execute();

        // Streamlined Competition Telemetry
        telemetry.addLine("=== EVERYBOT TELEOP (PP3 + IVY) ===");
        telemetry.addData("Alliance", GameState.alliance.getName());
        telemetry.addData("Drive Mode [Start Button]", driverAssist.getMode().getName());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Robot Pose", "X: %.1f | Y: %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addLine("--------------------------------");
        robot.catapult.addTelemetry(telemetry);
        robot.flowerArm.addTelemetry(telemetry);
    }

    protected void handleDriveControls() {
        // Cycle Drive Modes: ROBOT_CENTRIC -> FIELD_CENTRIC -> FC_TARGET_LOCK -> ROBOT_CENTRIC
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

        // Drive inputs (-Y is forward on gamepad sticks)
        driverAssist.update(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
    }

    protected void handleMechanismControls() {
        // -------------------------------------------------------------
        // INTAKE CONTROLS (Left Trigger = IN, Left Bumper = OUT/REVERSE)
        // -------------------------------------------------------------
        if (gamepad1.left_trigger > 0.2) {
            robot.intake.start();
        } else if (gamepad1.left_bumper) {
            robot.intake.reverse();
        } else {
            robot.intake.stop();
        }

        // -------------------------------------------------------------
        // CATAPULT LAUNCH CONTROLS (A Button or Right Trigger = Launch)
        // -------------------------------------------------------------
        if (gamepad1.aWasPressed() || gamepad1.rightTriggerWasPressed()) {
            Scheduler.schedule(robot.catapult.launchCommand());
        }

        // Manual Catapult Retract / Move Down
        if (gamepad1.rightBumperWasPressed()) {
            Scheduler.schedule(robot.catapult.retractToHomeCommand());
        }

        // -------------------------------------------------------------
        // FLOWER ARM SERVO CONTROLS (D-Pad Up = Up, Down = Ground, Left = Mid, Right = Flower)
        // -------------------------------------------------------------
        if (gamepad1.dpadUpWasPressed()) {
            robot.flowerArm.setUp();
        } else if (gamepad1.dpadDownWasPressed()) {
            robot.flowerArm.setDownGround();
        } else if (gamepad1.dpadLeftWasPressed()) {
            robot.flowerArm.setMid();
        } else if (gamepad1.dpadRightWasPressed()) {
            robot.flowerArm.setFlowerPosition();
        }
    }
}

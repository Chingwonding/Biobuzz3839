package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.configuration.Hardware;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.controlMethods;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

/**
 * Same mechanism controls as Vanilla, but the drivetrain goes through the Pedro follower.
 *
 * Drive:
 *   left stick      = translate, right stick X = turn
 *   right trigger   = slow mode (same scaling as Vanilla)
 *   options         = re-zero field-centric "forward" to the way the robot faces now
 *   left stick btn  = toggle field-centric / robot-centric
 * Mechanisms: identical to Vanilla Teleop.
 */
@TeleOp(name = "Pedro TeleOp")
public class PedroTeleOp extends OpMode {

    private final Hardware robot = new Hardware();
    private controlMethods controls;
    private Follower follower;

    private boolean fieldCentric = true;
    private double headingOffset = 0;

    private boolean lastShootTrigger = false;
    private boolean lastIntake = false;
    private boolean lastGate = false;
    private boolean lastReverse = false;
    private boolean lastReverseGate = false;
    private boolean lastCircle = false;
    private boolean lastStickButton = false;

    @Override
    public void init() {
        robot.initialization(hardwareMap);
        controls = new controlMethods(robot);
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void start() {
        // Continue from wherever auto left the robot.
        follower.setPose(PoseStorage.currentPose);
        headingOffset = PoseStorage.currentPose.heading();
        follower.update();
    }

    @Override
    public void loop() {
        // 1. Drive
        double slow = Math.max(Math.abs(1 - gamepad1.right_trigger), 0.3);
        double forward = -gamepad1.left_stick_y * slow;
        double strafe = gamepad1.left_stick_x * slow;
        // Pedro treats positive turn as counter-clockwise (left), so stick-right must be negative.
        double turn = -gamepad1.right_stick_x * slow;

        if (gamepad1.options) {
            headingOffset = follower.pose().heading();
        }
        if (gamepad1.left_stick_button && !lastStickButton) {
            fieldCentric = !fieldCentric;
        }
        lastStickButton = gamepad1.left_stick_button;

        DrivePowers powers = fieldCentric
                ? ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading() - headingOffset)
                : new DrivePowers(forward, strafe, turn);
        follower.manual(powers);
        follower.update();

        // 2. Mechanism toggles (same as Vanilla)
        boolean shootTrigger = gamepad1.right_trigger > 0.2f;
        if (shootTrigger && !lastShootTrigger) {
            controls.isShooting = !controls.isShooting;
        }
        lastShootTrigger = shootTrigger;

        if (gamepad1.right_bumper && !lastIntake) {
            controls.isIntaking = !controls.isIntaking;
        }
        lastIntake = gamepad1.right_bumper;

        if (gamepad1.x && !lastGate) {
            controls.isGating = !controls.isGating;
            controls.isGateReversing = false;
        }
        lastGate = gamepad1.x;

        if (gamepad1.left_bumper && !lastReverse) {
            controls.isReversing = !controls.isReversing;
        }
        lastReverse = gamepad1.left_bumper;

        if (gamepad1.square && !lastReverseGate) {
            controls.isGateReversing = !controls.isGateReversing;
            controls.isReversing = false;
        }
        lastReverseGate = gamepad1.square;

        if (gamepad1.triangle) {
            controls.stopAll();
        }

        if (gamepad1.circle && !lastCircle) {
            controls.timerShot = !controls.timerShot;
            if (controls.timerShot) {
                controls.shootTimer.reset();
            }
        }
        lastCircle = gamepad1.circle;

        controls.updateSubsystems();

        // 3. Telemetry
        Pose pose = follower.pose();
        telemetry.addLine("--- Robot Position ---");
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addLine();
        telemetry.addData("Drive mode", fieldCentric ? "Field-centric" : "Robot-centric");
        telemetry.addData("Shooter Velocity", robot.shooter.getVelocity());
        telemetry.addData("Gate Velocity", robot.gate.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        PoseStorage.currentPose = follower.pose();
        controls.stopAll();
    }
}

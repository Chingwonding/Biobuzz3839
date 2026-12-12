package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.configuration.Hardware;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.controlMethods;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.turret;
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
@Disabled
@TeleOp(name = "Red Hive Turret Test")
public class RedHiveTurretTest extends OpMode {

    // Pedro Visualizer frame, inches from the lower-left field corner.
    // Face +Y at this starting point so the red Hive is within the turret sweep.
    private static final Pose RED_TEST_START = new Pose(56.6, 9.7, Math.PI / 2);
    private static final double RED_HIVE_X = 58.5;
    private static final double HIVE_MIDLINE_Y = 70.7;
    private static final double CELL_OFFSET_Y = 9.42;
    private static final double CELL_SWITCH_MARGIN = 1.0;
    private static final double TURRET_LIMIT_DEG = 45.0;

    private final Hardware robot = new Hardware();
    private final turret turretControl = new turret(robot);
    private boolean trackingNorthCell;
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
        controls.autoCenterTurret = false;
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void start() {
        follower.setPose(RED_TEST_START);
        headingOffset = RED_TEST_START.heading();
        trackingNorthCell = RED_TEST_START.y() >= HIVE_MIDLINE_Y;
        follower.update();
        trackRedHive(follower.pose());
    }

    @Override
    public void loop() {
        // 1. Drive
        double slow = Math.max(Math.abs(1 - gamepad1.right_trigger), 0.3);
        double forward = -gamepad1.left_stick_y * slow;
        // Pedro treats positive strafe (+Y) as left, so stick right (+X) must be negated to strafe right.
        double strafe = -gamepad1.left_stick_x * slow;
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
        }
        lastGate = gamepad1.x;

        if (gamepad1.left_bumper && !lastReverse) {
            controls.isReversing = !controls.isReversing;
        }
        lastReverse = gamepad1.left_bumper;

        if (gamepad1.dpad_down && !lastReverseGate) {
            controls.reverseGateHalfTurn();
        }
        lastReverseGate = gamepad1.dpad_down;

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
        trackRedHive(pose);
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

    private void trackRedHive(Pose pose) {
        if (robot.turret == null || !Double.isFinite(pose.x())
                || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
            return;
        }

        if (pose.y() > HIVE_MIDLINE_Y + CELL_SWITCH_MARGIN) {
            trackingNorthCell = true;
        } else if (pose.y() < HIVE_MIDLINE_Y - CELL_SWITCH_MARGIN) {
            trackingNorthCell = false;
        }
        double cellY = HIVE_MIDLINE_Y + (trackingNorthCell ? CELL_OFFSET_Y : -CELL_OFFSET_Y);
        double dx = RED_HIVE_X - pose.x();
        double dy = cellY - pose.y();
        if (Math.hypot(dx, dy) < 1e-6) {
            return;
        }

        double error = Math.atan2(dy, dx) - pose.heading();
        double requestedDeg = Math.toDegrees(Math.atan2(Math.sin(error), Math.cos(error)));
        double commandDeg = Range.clip(requestedDeg, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);
        double center = Range.clip(controlMethods.TURRET_CENTER_POSITION,
                turret.MIN_POSITION, turret.MAX_POSITION);
        double servoDirection = Math.signum(turret.positionForAngle(TURRET_LIMIT_DEG)
                - turret.positionForAngle(-TURRET_LIMIT_DEG));
        // Interpolate from straight ahead to the corresponding servo limit.
        double sweepFraction = servoDirection * commandDeg / TURRET_LIMIT_DEG;
        double endpoint = sweepFraction < 0 ? turret.MIN_POSITION : turret.MAX_POSITION;
        double servoCommand = turretControl.setPosition(
                center + Math.abs(sweepFraction) * (endpoint - center));

        telemetry.addData("Red Hive cell", trackingNorthCell ? "North" : "South");
        telemetry.addData("Turret aim (deg)", "%.1f requested / %.1f limited", requestedDeg, commandDeg);
        telemetry.addData("Turret command", "%.3f", servoCommand);
    }

    @Override
    public void stop() {
        PoseStorage.currentPose = follower.pose();
        controls.stopAll();
    }
}

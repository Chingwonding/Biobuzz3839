package org.firstinspires.ftc.teamcode.TeleOps;

import static com.pedropathing.api.Paths.line;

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
 *   right trigger   = toggle timed shot when pressed
 *   left/right bumper = toggle intake/reverse intake
 *   circle           = reverse gate by half a turn
 *   D-pad            = save or return to one of four checkpoints
 *   left trigger + D-pad = replace the checkpoint in that slot
 */
@TeleOp(name = "Pedro TeleOp")
public class PedroTeleOp extends OpMode {

    private static final String[] CHECKPOINT_NAMES = {"Up", "Right", "Down", "Left"};
    private static final double MANUAL_OVERRIDE_THRESHOLD = 0.15;

    private final Hardware robot = new Hardware();
    private final Pose[] checkpoints = new Pose[CHECKPOINT_NAMES.length];
    private final boolean[] lastCheckpointButtons = new boolean[CHECKPOINT_NAMES.length];
    private int activeCheckpoint = -1;
    private controlMethods controls;
    private Follower follower;

    private boolean fieldCentric = true;
    private double headingOffset = 0;

    private boolean lastShootTrigger = false;
    private boolean lastIntake = false;
    private boolean lastGate = false;
    private boolean lastReverse = false;
    private boolean lastReverseGate = false;
    private boolean lastStickButton = false;

    @Override
    public void init() {
        robot.initialization(hardwareMap);
        controls = new controlMethods(robot);
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void start() {
        Pose start = startingPose();
        follower.setPose(start);
        headingOffset = start.heading();
        follower.update();
    }

    protected Pose startingPose() {
        return PoseStorage.currentPose;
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
        boolean stopPressed = gamepad1.triangle;
        boolean manualOverride = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y)
                > MANUAL_OVERRIDE_THRESHOLD
                || Math.abs(gamepad1.right_stick_x) > MANUAL_OVERRIDE_THRESHOLD;
        int checkpoint = readCheckpointPress();
        if (stopPressed || manualOverride) {
            activeCheckpoint = -1;
        }
        if (!stopPressed && checkpoint >= 0) {
            useCheckpoint(checkpoint, gamepad1.left_trigger > 0.2f, manualOverride);
        }

        if (stopPressed) {
            follower.manual(0.0, 0.0, 0.0);
        } else if (activeCheckpoint < 0) {
            follower.manual(powers);
        }
        follower.update();

        // 2. Mechanism toggles
        if (gamepad1.left_bumper && !lastIntake) {
            controls.isIntaking = !controls.isIntaking;
        }
        lastIntake = gamepad1.left_bumper;

        if (gamepad1.x && !lastGate) {
            controls.isGating = !controls.isGating;
        }
        lastGate = gamepad1.x;

        if (gamepad1.right_bumper && !lastReverse) {
            controls.isReversing = !controls.isReversing;
        }
        lastReverse = gamepad1.right_bumper;

        if (!stopPressed && gamepad1.circle && !lastReverseGate) {
            controls.reverseGateHalfTurn();
        }
        lastReverseGate = gamepad1.circle;

        boolean shootTrigger = gamepad1.right_trigger > 0.2f;
        if (stopPressed) {
            controls.stopAll();
        } else if (shootTrigger && !lastShootTrigger) {
            controls.timerShot = !controls.timerShot;
            if (controls.timerShot) {
                controls.shootTimer.reset();
            }
        }
        lastShootTrigger = shootTrigger;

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
        telemetry.addData("Checkpoint drive", activeCheckpoint < 0 ? "Manual"
                : CHECKPOINT_NAMES[activeCheckpoint] + " (" + follower.mode() + ")");
        for (int slot = 0; slot < checkpoints.length; slot++) {
            Pose saved = checkpoints[slot];
            telemetry.addData("Checkpoint " + CHECKPOINT_NAMES[slot], saved == null ? "Empty"
                    : String.format("(%.1f, %.1f, %.0f°)", saved.x(), saved.y(),
                            Math.toDegrees(saved.heading())));
        }
        telemetry.update();
    }

    private int readCheckpointPress() {
        boolean[] pressed = {gamepad1.dpad_up, gamepad1.dpad_right,
                gamepad1.dpad_down, gamepad1.dpad_left};
        int selected = -1;
        for (int slot = 0; slot < pressed.length; slot++) {
            if (selected < 0 && pressed[slot] && !lastCheckpointButtons[slot]) {
                selected = slot;
            }
            lastCheckpointButtons[slot] = pressed[slot];
        }
        return selected;
    }

    private void useCheckpoint(int slot, boolean replace, boolean manualOverride) {
        Pose current = follower.pose();
        Pose saved = checkpoints[slot];
        if (replace || saved == null) {
            activeCheckpoint = -1;
            checkpoints[slot] = new Pose(current.x(), current.y(), current.heading());
        } else if (!manualOverride) {
            activeCheckpoint = slot;
            if (Math.hypot(saved.x() - current.x(), saved.y() - current.y()) < 0.5) {
                follower.hold(saved);
                return;
            }

            double headingDelta = Math.IEEEremainder(saved.heading() - current.heading(), 2 * Math.PI);
            follower.follow(line(current, saved)
                    .heading((curve, t) -> current.heading() + t * headingDelta));
        }
    }

    @Override
    public void stop() {
        PoseStorage.currentPose = follower.pose();
        follower.stop();
        follower.drivetrain.stop();
        controls.stopAll();
    }
}

package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.configuration.Hardware;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.controlMethods;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

@Autonomous(name = "Pedro Farside Auto")
public class PedroFarsideAuto extends LinearOpMode {
    private static final Pose START = new Pose(55.3, 7.8, 0.0);
    private static final Pose SHOOTING_SPOT = new Pose(35.8, 30.8, Math.toRadians(40));
    private static final Pose GARDEN_ENTRY = new Pose(15.4, 30.7, Math.toRadians(270));
    private static final Pose GARDEN_EXIT = new Pose(10.0, 9.2, Math.toRadians(270));
    private static final Pose PARK_DEPARTURE = new Pose(35.8, 30.8, 0.0);
    private static final Pose PARK = PedroFarLeaveAndPark.PARK;

    private Follower follower;
    private controlMethods controls;

    @Override
    public void runOpMode() {
        Hardware robot = new Hardware();
        robot.initialization(hardwareMap);
        controls = new controlMethods(robot);
        follower = Constants.create(hardwareMap);
        follower.setPose(START);

        telemetry.addData("Start", "(55.3, 7.8), 0°");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        try {
            if (!drivePath("1. Preload shooting spot", START, SHOOTING_SPOT)
                    || !shoot("Preload shots")) {
                return;
            }

            controls.isIntaking = true;
            if (!drivePath("2. Garden entry", SHOOTING_SPOT, GARDEN_ENTRY)
                    || !drivePath("3. Garden pickup", GARDEN_ENTRY, GARDEN_EXIT)) {
                return;
            }

            controls.isIntaking = false;
            if (!drivePath("4. Return to shooting spot", GARDEN_EXIT, SHOOTING_SPOT)
                    || !shoot("Garden shots") || !faceParkHeading()) {
                return;
            }

            drivePath("5. Park", PARK_DEPARTURE, PARK);
        } finally {
            PoseStorage.currentPose = follower.pose();
            follower.stop();
            follower.drivetrain.stop();
            controls.stopAll();
        }
    }

    private boolean drivePath(String stage, Pose start, Pose end) {
        if (!opModeIsActive()) {
            return false;
        }
        double headingChange = Math.IEEEremainder(end.heading() - start.heading(), 2.0 * Math.PI);
        Path path = line(start, end).heading((curve, t) -> start.heading() + t * headingChange);
        follower.follow(path);

        do {
            updateRobot(stage);
        } while (opModeIsActive() && (follower.following() || follower.isBusy()));

        return opModeIsActive();
    }

    private boolean shoot(String stage) {
        if (!opModeIsActive()) {
            return false;
        }
        controls.shootTimer.reset();
        controls.timerShot = true;
        while (opModeIsActive() && controls.timerShot) {
            updateRobot(stage);
        }
        return opModeIsActive();
    }

    private boolean faceParkHeading() {
        // Path 4 arrives at 40°. Turn in place before following path 5 at 0°.
        follower.hold(PARK_DEPARTURE);
        ElapsedTime turnTimer = new ElapsedTime();
        while (opModeIsActive() && turnTimer.seconds() < 2.0) {
            updateRobot("Turn to 0° for park");
            double error = Math.IEEEremainder(
                    PARK_DEPARTURE.heading() - follower.pose().heading(), 2.0 * Math.PI);
            if (Math.abs(error) < Math.toRadians(3.0)) {
                break;
            }
        }
        return opModeIsActive();
    }

    private void updateRobot(String stage) {
        follower.update();
        controls.updateSubsystems();
        telemetry.addData("Stage", stage);
        telemetry.update();
        idle();
    }
}

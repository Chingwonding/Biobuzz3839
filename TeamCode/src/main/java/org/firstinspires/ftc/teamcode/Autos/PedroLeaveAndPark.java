package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.configuration.Hardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

abstract class PedroLeaveAndPark extends LinearOpMode {
    abstract Pose[] route();

    @Override
    public final void runOpMode() {
        Pose[] route = route();
        Pose start = route[0];
        Hardware robot = new Hardware();
        robot.initialization(hardwareMap);
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(start);

        telemetry.addData("Start", "(%.1f, %.1f), 0°", start.x(), start.y());
        telemetry.addData("Park", "(%.1f, %.1f), 0°",
                route[route.length - 1].x(), route[route.length - 1].y());
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        try {
            for (int index = 1; index < route.length && opModeIsActive(); index++) {
                followSegment(follower, route[index - 1], route[index]);
            }
        } finally {
            PoseStorage.currentPose = follower.pose();
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    private void followSegment(Follower follower, Pose start, Pose end) {
        if (!opModeIsActive()) {
            return;
        }

        follower.follow(line(start, end).constant(0.0));
        telemetry.addData("Heading to", "(%.1f, %.1f)", end.x(), end.y());
        telemetry.update();
        do {
            follower.update();
            idle();
        } while (opModeIsActive() && (follower.following() || follower.isBusy()));
    }
}

package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Pedro Short Leave and Park")
public class PedroShortLeaveAndPark extends PedroLeaveAndPark {
    public static final Pose START = new Pose(13.7, 117.6, 0.0);

    @Override
    Pose[] route() {
        return new Pose[] {START, new Pose(13.7, 133.5, 0.0)};
    }
}

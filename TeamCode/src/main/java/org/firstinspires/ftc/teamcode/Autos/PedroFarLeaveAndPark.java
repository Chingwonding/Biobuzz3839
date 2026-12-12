package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Pedro Far Leave and Park")
public class PedroFarLeaveAndPark extends PedroLeaveAndPark {
    public static final Pose START = new Pose(8.5, 81.3, 0.0);
    static final Pose PARK = new Pose(10.1, 96.6, 0.0);

    @Override
    Pose[] route() {
        return new Pose[] {START, PARK};
    }
}

package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Autos.PedroShortLeaveAndPark;

@TeleOp(name = "Pedro Short TeleOp")
public class PedroShortTeleOp extends PedroTeleOp {
    @Override
    protected Pose startingPose() {
        return PedroShortLeaveAndPark.START;
    }
}

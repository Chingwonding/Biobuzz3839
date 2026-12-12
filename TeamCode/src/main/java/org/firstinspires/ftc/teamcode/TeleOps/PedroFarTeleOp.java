package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Autos.PedroFarLeaveAndPark;

@TeleOp(name = "Pedro Far TeleOp")
public class PedroFarTeleOp extends PedroTeleOp {
    @Override
    protected Pose startingPose() {
        return PedroFarLeaveAndPark.START;
    }
}

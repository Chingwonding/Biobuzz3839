package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

/** Carries the robot's final auto pose into TeleOp (static fields survive between OpModes). */
public class PoseStorage {
    public static Pose currentPose = Pose.zero();
}

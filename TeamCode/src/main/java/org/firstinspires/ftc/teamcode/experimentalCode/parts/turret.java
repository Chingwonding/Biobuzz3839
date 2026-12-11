package org.firstinspires.ftc.teamcode.experimentalCode.parts;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.configuration.Hardware;

/**
 * Servo turret that can be aimed in degrees.
 *
 * Calibration: put the turret at two servo positions, measure the real angle at each,
 * and enter them below (or live in FTC Dashboard under "turret"). Angles in between and
 * beyond are found by linear interpolation through those two points.
 */
@Config
public class turret {

    // --- Calibration point 1 ---
    public static double POSITION_1 = 0.25;
    public static double ANGLE_1_DEG = -90;

    // --- Calibration point 2 ---
    public static double POSITION_2 = 0.75;
    public static double ANGLE_2_DEG = 90;

    // Safety limits on the servo position (keep the turret off its hard stops / wires).
    public static double MIN_POSITION = 0.0;
    public static double MAX_POSITION = 1.0;

    private final Hardware hardware;

    public turret(Hardware hardware) {
        this.hardware = hardware;
    }

    /** Servo position (0..1) that corresponds to the given angle, by linear interpolation. */
    public static double positionForAngle(double angleDeg) {
        double angleSpan = ANGLE_2_DEG - ANGLE_1_DEG;
        if (Math.abs(angleSpan) < 1e-9) {
            return POSITION_1; // Bad calibration (both angles equal); don't divide by zero.
        }
        double slope = (POSITION_2 - POSITION_1) / angleSpan;
        return POSITION_1 + (angleDeg - ANGLE_1_DEG) * slope;
    }

    /** Angle (degrees) that a servo position corresponds to: the inverse of positionForAngle. */
    public static double angleForPosition(double position) {
        double positionSpan = POSITION_2 - POSITION_1;
        if (Math.abs(positionSpan) < 1e-9) {
            return ANGLE_1_DEG;
        }
        double slope = (ANGLE_2_DEG - ANGLE_1_DEG) / positionSpan;
        return ANGLE_1_DEG + (position - POSITION_1) * slope;
    }

    /** Aim the turret at an angle in degrees. Returns the (clipped) servo position sent. */
    public double setAngle(double angleDeg) {
        return setPosition(positionForAngle(angleDeg));
    }

    /** Send a raw servo position, clipped to the safety limits. Returns the position sent. */
    public double setPosition(double position) {
        double clipped = Range.clip(position, MIN_POSITION, MAX_POSITION);
        hardware.turret.setPosition(clipped);
        return clipped;
    }

    /** True if the requested angle is outside what the safety limits allow. */
    public static boolean isAngleReachable(double angleDeg) {
        double p = positionForAngle(angleDeg);
        return p >= MIN_POSITION && p <= MAX_POSITION;
    }

    public double getPosition() {
        return hardware.turret.getPosition();
    }

    public double getAngle() {
        return angleForPosition(getPosition());
    }
}

package org.firstinspires.ftc.teamcode.experimentalCode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.configuration.Hardware;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.turret;

/**
 * Turret tester, driven from FTC Dashboard (http://192.168.43.1:8080/dash).
 *
 * In the Dashboard "Configuration" panel:
 *   TurretTester.MODE            POSITION = send TARGET_POSITION straight to the servo
 *                                ANGLE    = aim at TARGET_ANGLE_DEG using the calibration
 *   TurretTester.TARGET_POSITION raw servo position 0..1
 *   TurretTester.TARGET_ANGLE_DEG angle to aim at, in degrees
 *   turret.POSITION_1 / ANGLE_1_DEG / POSITION_2 / ANGLE_2_DEG  calibration points
 *
 * Gamepad 1 (works with or without Dashboard):
 *   A           toggle POSITION / ANGLE mode
 *   dpad up/dn  POSITION: +/-0.01   ANGLE: +/-1 deg
 *   bumpers     POSITION: +/-0.05   ANGLE: +/-10 deg
 *
 * Calibrating: in POSITION mode, move the turret to two spots, measure the real angle at
 * each, and type both (position, angle) pairs into the turret config. Then switch to ANGLE
 * mode and type any angle. Dashboard changes are lost on restart, so copy the final
 * calibration numbers into turret.java.
 */
@Config
@TeleOp(name = "Turret Tester", group = "Test")
public class TurretTester extends LinearOpMode {

    public enum Mode { POSITION, ANGLE }

    public static Mode MODE = Mode.POSITION;
    public static double TARGET_POSITION = 0.5;
    public static double TARGET_ANGLE_DEG = 0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Hardware robot = new Hardware();
        robot.initialization(hardwareMap);
        turret turret = new turret(robot);

        telemetry.addLine("Open FTC Dashboard and edit TurretTester / turret values.");
        telemetry.update();

        waitForStart();

        Gamepad previous = new Gamepad();
        Gamepad current = new Gamepad();

        while (opModeIsActive()) {
            previous.copy(current);
            current.copy(gamepad1);
            if (handleGamepad(current, previous)) {
                // Push gamepad changes back so the Dashboard config panel shows them.
                FtcDashboard.getInstance().updateConfig();
            }

            double sent;
            if (MODE == Mode.ANGLE) {
                sent = turret.setAngle(TARGET_ANGLE_DEG);
                telemetry.addData("Target angle (deg)", "%.1f", TARGET_ANGLE_DEG);
                telemetry.addData("Interpolated position", "%.4f", turret.positionForAngle(TARGET_ANGLE_DEG));
                if (!turret.isAngleReachable(TARGET_ANGLE_DEG)) {
                    telemetry.addLine("WARNING: angle is outside the safe range; position was clipped.");
                }
            } else {
                sent = turret.setPosition(TARGET_POSITION);
                telemetry.addData("Target position", "%.4f", TARGET_POSITION);
            }

            telemetry.addData("Mode", MODE);
            telemetry.addData("Servo position sent", "%.4f", sent);
            telemetry.addData("Estimated angle (deg)", "%.1f", turret.angleForPosition(sent));
            telemetry.addData("Calibration", "(%.3f -> %.1f°)  (%.3f -> %.1f°)",
                    turret.POSITION_1, turret.ANGLE_1_DEG, turret.POSITION_2, turret.ANGLE_2_DEG);
            telemetry.addData("Servo port reports", "%.4f", robot.turret.getPosition());
            telemetry.update();
        }
    }

    /** Returns true if a button changed a value. */
    private boolean handleGamepad(Gamepad now, Gamepad before) {
        boolean changed = false;
        if (now.a && !before.a) {
            MODE = (MODE == Mode.POSITION) ? Mode.ANGLE : Mode.POSITION;
            changed = true;
        }

        double step = 0;
        if (now.dpad_up && !before.dpad_up) step = 1;
        if (now.dpad_down && !before.dpad_down) step = -1;
        if (now.right_bumper && !before.right_bumper) step = 5;
        if (now.left_bumper && !before.left_bumper) step = -5;

        if (step != 0) {
            if (MODE == Mode.POSITION) {
                TARGET_POSITION = Range.clip(TARGET_POSITION + step * 0.01, 0, 1);
            } else {
                TARGET_ANGLE_DEG += step * (Math.abs(step) == 5 ? 2 : 1); // 1 deg or 10 deg
            }
            changed = true;
        }
        return changed;
    }
}

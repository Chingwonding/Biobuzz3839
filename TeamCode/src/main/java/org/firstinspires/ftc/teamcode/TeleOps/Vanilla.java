package org.firstinspires.ftc.teamcode.TeleOps;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.configuration.Hardware;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.controlMethods;
import org.firstinspires.ftc.teamcode.experimentalCode.parts.turret;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

@TeleOp(name = "Vanilla Teleop")
public class Vanilla extends LinearOpMode {

    // PIDF tuning parameters configurable via FTC Dashboard
    public static volatile double kP = controlMethods.DEFAULT_SHOOTER_KP;
    public static volatile double kI = controlMethods.DEFAULT_SHOOTER_KI;
    public static volatile double kD = controlMethods.DEFAULT_SHOOTER_KD;
    public static volatile double kF = controlMethods.DEFAULT_SHOOTER_KF;
    public static volatile double targetVelocity = 1500.0;

    private Hardware robot = new Hardware();
    private controlMethods controls;

    private boolean lastXState = false;
    private boolean lastAState = false;
    private boolean lastGateState = false;
    private boolean lastReverseState = false;

    private static void registerTuningValue(FtcDashboard dashboard, String name,
                                            DoubleSupplier getter, DoubleConsumer setter) {
        dashboard.addConfigVariable("Vanilla", name, new ValueProvider<Double>() {
            @Override
            public Double get() {
                return getter.getAsDouble();
            }

            @Override
            public void set(Double value) {
                setter.accept(value);
            }
        }, false);
    }

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        registerTuningValue(dashboard, "kP", () -> kP, value -> kP = value);
        registerTuningValue(dashboard, "kI", () -> kI, value -> kI = value);
        registerTuningValue(dashboard, "kD", () -> kD, value -> kD = value);
        registerTuningValue(dashboard, "kF", () -> kF, value -> kF = value);
        registerTuningValue(dashboard, "targetVelocity", () -> targetVelocity,
                value -> targetVelocity = value);
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        robot.initialization(hardwareMap);
        controls = new controlMethods(robot);
        controls.autoCenterTurret = false;
        turret turretControl = new turret(robot);
        boolean lastTurretLeft = false;
        boolean lastTurretRight = false;

        waitForStart();

        while (opModeIsActive()) {
            // Live update PIDF coefficients & target velocity from Dashboard
            PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);
            double requestedVelocity = targetVelocity;
            robot.shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            controls.shooterTargetVelocity = requestedVelocity;
            telemetry.addData("Raw kP", Vanilla.kP);
            telemetry.addData("Raw kI", Vanilla.kI);
            telemetry.addData("Raw kD", Vanilla.kD);
            telemetry.addData("Raw kF", Vanilla.kF);

            // 1. Drive Controls
            controls.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, gamepad1.right_trigger);

            // 2. Button Toggle Controls
            boolean shootTriggerPressed = gamepad1.right_trigger > 0.2f;
            if (shootTriggerPressed && !lastXState) {
                controls.isShooting = !controls.isShooting;
            }
            lastXState = shootTriggerPressed;

            if (gamepad1.left_bumper && !lastAState) {
                controls.isIntaking = !controls.isIntaking;
            }
            lastAState = gamepad1.left_bumper;

            if (gamepad1.square && !lastGateState) {
                controls.isGating = !controls.isGating;
                }
            lastGateState = gamepad1.square;

            if (gamepad1.right_bumper && !lastReverseState) {
                controls.isReversing = !controls.isReversing;
            }
            lastReverseState = gamepad1.right_bumper;

            if (gamepad1.triangle) {
                controls.stopAll();
            }

            // Adjust only on a new D-pad press. Keep the last command on release.
            boolean turretLeft = gamepad1.dpad_left;
            boolean turretRight = gamepad1.dpad_right;
            int turretStep = (turretRight && !lastTurretRight ? 1 : 0)
                    - (turretLeft && !lastTurretLeft ? 1 : 0);
            lastTurretLeft = turretLeft;
            lastTurretRight = turretRight;
            if (robot.turret != null && !controls.isShooting && turretStep != 0) {
                double position = turretControl.getPosition();
                if (Double.isNaN(position)) {
                    position = controlMethods.TURRET_CENTER_POSITION;
                }
                turretControl.setPosition(position + turretStep * 0.01);
            }

            // 3. Update Subsystems
            controls.updateSubsystems();
            if (robot.turret != null) {
                telemetry.addData("Turret command", "%.3f", robot.turret.getPosition());
            }

            // 4. Telemetry Outputs (plotted on FTC Dashboard graph)
            double currentVelocity = robot.shooter.getVelocity();
            PIDFCoefficients hubPIDF = robot.shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);

            telemetry.addData("Target Velocity", requestedVelocity);
            telemetry.addData("Shooter Velocity", currentVelocity);
            telemetry.addData("Error", requestedVelocity - currentVelocity);
            telemetry.addData("Gate Velocity", robot.gate.getVelocity());

            // PIDF requested from the hub on this loop
            telemetry.addData("Req kP", pidf.p);
            telemetry.addData("Req kI", pidf.i);
            telemetry.addData("Req kD", pidf.d);
            telemetry.addData("Req kF", pidf.f);

            // Hub Readback PIDF (Actual motor controller settings)
            telemetry.addData("Hub kP", hubPIDF.p);
            telemetry.addData("Hub kI", hubPIDF.i);
            telemetry.addData("Hub kD", hubPIDF.d);
            telemetry.addData("Hub kF", hubPIDF.f);

            telemetry.update();
        }
    }
}

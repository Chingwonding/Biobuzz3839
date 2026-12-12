package org.firstinspires.ftc.teamcode.experimentalCode.parts;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.configuration.Hardware;

public class controlMethods {
    public static final double DEFAULT_SHOOTER_KP = 80.0;
    public static final double DEFAULT_SHOOTER_KI = 0.0;
    public static final double DEFAULT_SHOOTER_KD = 0.0;
    public static final double DEFAULT_SHOOTER_KF = 12.87;

    public Hardware robot;
    public shooter shooter;
    public intake intake;
    public gate gate;
    public ElapsedTime shootTimer = new ElapsedTime();

    // State Flags
    public boolean isShooting = false;
    public boolean isIntaking = false;
    public boolean isGating = false;
    public boolean isReversing = false;
    public boolean timerShot = false;

    private final ElapsedTime gateReverseTimer = new ElapsedTime();
    private boolean gateReversing;

    public static final double TURRET_CENTER_POSITION = 0.514;
    public boolean autoCenterTurret = true;
    public double shooterTargetVelocity = 1500.0;

    public controlMethods(Hardware hardware) {
        this.robot = hardware;
        this.shooter = new shooter(hardware);
        this.intake = new intake(hardware);
        this.gate = new gate(hardware);
        robot.shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(DEFAULT_SHOOTER_KP, DEFAULT_SHOOTER_KI,
                        DEFAULT_SHOOTER_KD, DEFAULT_SHOOTER_KF));
    }

    public void updateSubsystems() {
        if (timerShot) {
            cancelGateReverse();
            timedShooter();
            return;
        }

        // Shooter Control
        if (isShooting) {
            shooter.setVelocity(shooterTargetVelocity);
        } else {
            shooter.stop();
        }

        // Turret Servo Positioning
        if (autoCenterTurret && !isShooting && robot.turret != null) {
            robot.turret.setPosition(TURRET_CENTER_POSITION);
        }

        // Intake Control (Consolidated to prevent power fighting)
        if (isIntaking) {
            robot.intake.setPower(-0.99);
        } else if (isReversing) {
            robot.intake.setPower(0.99);
        } else {
            robot.intake.setPower(0);
        }

        // Gate Control (Consolidated to prevent power/velocity fighting)
        if (isGating) {
            cancelGateReverse();
            robot.gate.setVelocity(1100);
        } else if (gateReversing) {
            if (!robot.gate.isBusy() || gateReverseTimer.seconds() >= 2.0) {
                cancelGateReverse();
            }
        } else {
            robot.gate.setPower(0);
        }
    }

    public void reverseGateHalfTurn() {
        if (timerShot || gateReversing) {
            return;
        }

        // The gate wheel is assumed to turn once per motor output revolution.
        int halfTurnTicks = (int) Math.round(robot.gate.getMotorType().getTicksPerRev() / 2.0);
        if (halfTurnTicks <= 0) {
            return;
        }

        isGating = false;
        robot.gate.setTargetPosition(robot.gate.getCurrentPosition() - halfTurnTicks);
        robot.gate.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.gate.setPower(0.5);
        gateReverseTimer.reset();
        gateReversing = true;
    }

    private void cancelGateReverse() {
        if (gateReversing) {
            robot.gate.setPower(0);
            robot.gate.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            gateReversing = false;
        }
    }

    public void timedShooter() {
        double elapsed = shootTimer.seconds();
        if (elapsed >= 3.5) {
            stopAll();
            return;
        }

        robot.shooter.setVelocity(shooterTargetVelocity);
        robot.intake.setPower(-0.99);
        robot.gate.setVelocity(elapsed < 1.5 ? 0 : 1050);
    }

    public void stopAll() {
        cancelGateReverse();
        robot.shooter.setVelocity(0);
        robot.intake.setVelocity(0);
        robot.gate.setVelocity(0);

        isShooting = false;
        isIntaking = false;
        isGating = false;
        isReversing = false;
        timerShot = false;
    }

    public void shootAll() {
        robot.shooter.setVelocity(1700);
        robot.intake.setVelocity(430);
        robot.gate.setVelocity(430);
    }
//test
    public void drive(double forward, double right, double rotate, float rightTrigger) {
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        double max = Math.max(Math.abs(frontRightPower),
                Math.max(Math.abs(backLeftPower),
                        Math.max(Math.abs(frontLeftPower),
                                Math.abs(backRightPower))));

        double scaleFactor = (max > 1) ? (1.0 / max) : 1.0;
        scaleFactor *= Math.max(Math.abs(1 - rightTrigger), 0.3);

        robot.setPower(frontRightPower * scaleFactor, backRightPower * scaleFactor, backLeftPower * scaleFactor, frontLeftPower * scaleFactor);
    }
}

package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Common mechanism actions for autonomous routines (Shooter, Servos, Intake).
 * Uses nested RobotConfig sub-headings for clean categorized parameter tuning in Panels.
 */
@Configurable
public class AutonomousActions {

    private DcMotorEx intakeMotor;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectorShooter;
    private Servo pollenServo;
    private Servo nectorServo;

    // Timers & Background Auto-Reset Flags
    private double actionTimerEndTime = 0;
    private double pollenResetTime = 0;
    private double nectorResetTime = 0;

    private boolean actionInProgress = false;
    private boolean pollenNeedsReset = false;
    private boolean nectorNeedsReset = false;

    // Multi-fire background runner state
    private boolean isMultiFiring = false;
    private int multiFireTotalCount = 0;
    private int multiFireCompletedCount = 0;
    private double multiFirePulseEndTime = 0;
    private double multiFireNextTriggerTime = 0;
    private double pollenFireDuration = 1.0;
    private double nectorFireDuration = 1.0;
    private double multiFirePauseDuration = 0.3;

    public void init(DcMotorEx intake, DcMotorEx pollenShooter, DcMotorEx nectorShooter, Servo pollenServo, Servo nectorServo) {
        this.intakeMotor = intake;
        this.pollenShooter = pollenShooter;
        this.nectorShooter = nectorShooter;
        this.pollenServo = pollenServo;
        this.nectorServo = nectorServo;
        this.actionInProgress = false;
        this.pollenNeedsReset = false;
        this.nectorNeedsReset = false;
        this.isMultiFiring = false;
        resetServos();
    }

    private double centerDegreesToCommand() {
        return RobotConfig.SystemSettings.SERVO_CENTER_DEG / RobotConfig.SystemSettings.SERVO_TOTAL_RANGE_DEG;
    }

    private double centerRelativeDegreesToCommand(double relativeDegrees, boolean isCCW) {
        double absoluteDegrees = isCCW ? (RobotConfig.SystemSettings.SERVO_CENTER_DEG + relativeDegrees) : (RobotConfig.SystemSettings.SERVO_CENTER_DEG - relativeDegrees);
        return Math.max(0.0, Math.min(1.0, absoluteDegrees / RobotConfig.SystemSettings.SERVO_TOTAL_RANGE_DEG));
    }

    public void resetServos() {
        if (pollenServo != null) pollenServo.setPosition(centerDegreesToCommand());
        if (nectorServo != null) nectorServo.setPosition(centerDegreesToCommand());
    }

    /** Background update loop called repeatedly to check servo reset timers and multi-fire sequences. */
    public void update(double runtimeSec) {
        // 1. Servo auto-reset check
        if (pollenNeedsReset && runtimeSec >= pollenResetTime) {
            if (pollenServo != null) pollenServo.setPosition(centerDegreesToCommand());
            pollenNeedsReset = false;
        }
        if (nectorNeedsReset && runtimeSec >= nectorResetTime) {
            if (nectorServo != null) nectorServo.setPosition(centerDegreesToCommand());
            nectorNeedsReset = false;
        }

        // 2. Multi-fire sequence background runner
        if (isMultiFiring) {
            if (multiFireCompletedCount < multiFireTotalCount && runtimeSec >= multiFireNextTriggerTime) {
                triggerBothServos(pollenFireDuration, nectorFireDuration, runtimeSec);
                multiFirePulseEndTime = runtimeSec + Math.max(pollenFireDuration, nectorFireDuration);
                multiFireNextTriggerTime = multiFirePulseEndTime + multiFirePauseDuration;
                multiFireCompletedCount++;
            } else if (multiFireCompletedCount >= multiFireTotalCount && runtimeSec >= multiFirePulseEndTime) {
                isMultiFiring = false;
            }
        }
    }

    public void update() {
        update(System.currentTimeMillis() / 1000.0);
    }

    // =========================================================================
    // 1) SHOOTER MOTOR ACTIONS (ATOMIC & TIMED)
    // =========================================================================

    /** Starts Pollen shooter motor immediately (Non-blocking for parallel driving). */
    public void startPollenShooter() {
        if (pollenShooter != null) {
            pollenShooter.setDirection(RobotConfig.PollenShooter.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            try {
                pollenShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(RobotConfig.PollenShooter.P, RobotConfig.PollenShooter.I, RobotConfig.PollenShooter.D, RobotConfig.PollenShooter.F));
                pollenShooter.setVelocity(RobotConfig.PollenShooter.MAX_SPEED);
            } catch (Exception ignored) {}
        }
    }

    /** Starts Nector shooter motor immediately (Non-blocking for parallel driving). */
    public void startNectorShooter() {
        if (nectorShooter != null) {
            nectorShooter.setDirection(RobotConfig.NectorShooter.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            try {
                nectorShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(RobotConfig.NectorShooter.P, RobotConfig.NectorShooter.I, RobotConfig.NectorShooter.D, RobotConfig.NectorShooter.F));
                nectorShooter.setVelocity(RobotConfig.NectorShooter.MAX_SPEED);
            } catch (Exception ignored) {}
        }
    }

    /** Starts both Pollen & Nector shooter motors immediately (Non-blocking). */
    public void startBothShooters() {
        startPollenShooter();
        startNectorShooter();
    }

    /** Starts both shooter motors and waits for spinupTimeSec duration. */
    public boolean startShooterMotors(double spinupTimeSec, double runtime) {
        if (!actionInProgress) {
            startBothShooters();
            actionTimerEndTime = runtime + spinupTimeSec;
            actionInProgress = true;
        }

        if (runtime >= actionTimerEndTime) {
            actionInProgress = false;
            return true;
        }
        return false;
    }

    public boolean startShooterMotors(double runtime) {
        return startShooterMotors(RobotConfig.SystemSettings.SHOOTER_SPINUP_TIME_SEC, runtime);
    }

    /** Stops Pollen shooter motor. */
    public void stopPollenShooter() {
        if (pollenShooter != null) {
            pollenShooter.setVelocity(0);
            pollenShooter.setPower(0);
        }
    }

    /** Stops Nector shooter motor. */
    public void stopNectorShooter() {
        if (nectorShooter != null) {
            nectorShooter.setVelocity(0);
            nectorShooter.setPower(0);
        }
    }

    /** Stops both shooter motors. */
    public void stopShooterMotors() {
        stopPollenShooter();
        stopNectorShooter();
    }

    // =========================================================================
    // 2) SERVO FIRE ACTIONS (TRIGGER & AUTO-RESET)
    // =========================================================================

    /** Triggers Pollen servo to fire angle for activeTimeSec, then sets background auto-reset. */
    public void triggerPollenServo(double activeTimeSec, double runtime) {
        if (pollenServo != null) {
            pollenServo.setPosition(centerRelativeDegreesToCommand(RobotConfig.PollenServo.RELATIVE_DEG, RobotConfig.PollenServo.CCW));
            pollenResetTime = runtime + activeTimeSec;
            pollenNeedsReset = true;
        }
    }

    public void triggerPollenServo(double activeTimeSec) {
        triggerPollenServo(activeTimeSec, System.currentTimeMillis() / 1000.0);
    }

    /** Triggers Nector servo to fire angle for activeTimeSec, then sets background auto-reset. */
    public void triggerNectorServo(double activeTimeSec, double runtime) {
        if (nectorServo != null) {
            nectorServo.setPosition(centerRelativeDegreesToCommand(RobotConfig.NectorServo.RELATIVE_DEG, RobotConfig.NectorServo.CCW));
            nectorResetTime = runtime + activeTimeSec;
            nectorNeedsReset = true;
        }
    }

    public void triggerNectorServo(double activeTimeSec) {
        triggerNectorServo(activeTimeSec, System.currentTimeMillis() / 1000.0);
    }

    /** Triggers both Pollen and Nector servos for their respective fire durations. */
    public void triggerBothServos(double pollenTimeSec, double nectorTimeSec, double runtime) {
        triggerPollenServo(pollenTimeSec, runtime);
        triggerNectorServo(nectorTimeSec, runtime);
    }

    /** Starts background multi-fire sequence. */
    public void startMultiFire(int count, double pollenTimeSec, double nectorTimeSec, double pauseSec, double runtime) {
        this.multiFireTotalCount = count;
        this.multiFireCompletedCount = 0;
        this.pollenFireDuration = pollenTimeSec;
        this.nectorFireDuration = nectorTimeSec;
        this.multiFirePauseDuration = pauseSec;
        this.isMultiFiring = true;

        triggerBothServos(pollenFireDuration, nectorFireDuration, runtime);
        multiFirePulseEndTime = runtime + Math.max(pollenFireDuration, nectorFireDuration);
        multiFireNextTriggerTime = multiFirePulseEndTime + multiFirePauseDuration;
        multiFireCompletedCount = 1;
    }

    public void startMultiFire(int count, double runtime) {
        startMultiFire(count, RobotConfig.PollenServo.FIRE_TIME_SEC, RobotConfig.NectorServo.FIRE_TIME_SEC, RobotConfig.SystemSettings.AUTON_BETWEEN_FIRE_PAUSE_SEC, runtime);
    }

    public void startMultiFire(int count) {
        startMultiFire(count, System.currentTimeMillis() / 1000.0);
    }

    public boolean firePollen(double activeTimeSec, double runtime) {
        triggerPollenServo(activeTimeSec, runtime);
        return true;
    }

    public boolean firePollen(double runtime) {
        triggerPollenServo(RobotConfig.PollenServo.FIRE_TIME_SEC, runtime);
        return true;
    }

    public boolean fireNector(double activeTimeSec, double runtime) {
        triggerNectorServo(activeTimeSec, runtime);
        return true;
    }

    public boolean fireNector(double runtime) {
        triggerNectorServo(RobotConfig.NectorServo.FIRE_TIME_SEC, runtime);
        return true;
    }

    public boolean fireBothServos(double pollenTimeSec, double nectorTimeSec, double runtime) {
        triggerBothServos(pollenTimeSec, nectorTimeSec, runtime);
        return true;
    }

    public boolean fireBothServos(double fireTimeSec, double runtime) {
        return fireBothServos(fireTimeSec, fireTimeSec, runtime);
    }

    public boolean fireBothServos(double runtime) {
        return fireBothServos(RobotConfig.PollenServo.FIRE_TIME_SEC, RobotConfig.NectorServo.FIRE_TIME_SEC, runtime);
    }

    // =========================================================================
    // 3) INTAKE ACTIONS (ATOMIC & NON-BLOCKING)
    // =========================================================================

    /** Starts intake motor to bring elements in (Non-blocking). */
    public void captureElements() {
        if (intakeMotor != null) {
            intakeMotor.setDirection(RobotConfig.Intake.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            try {
                intakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(RobotConfig.Intake.P, RobotConfig.Intake.I, RobotConfig.Intake.D, RobotConfig.Intake.F));
                intakeMotor.setVelocity(RobotConfig.Intake.INTAKE_SPEED);
            } catch (Exception ignored) {}
        }
    }

    /** Starts intake motor in reverse to push out elements (Non-blocking). */
    public void spitOutElements() {
        if (intakeMotor != null) {
            intakeMotor.setDirection(RobotConfig.Intake.REVERSE ? DcMotorSimple.Direction.FORWARD : DcMotorSimple.Direction.REVERSE);
            try {
                intakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(RobotConfig.Intake.P, RobotConfig.Intake.I, RobotConfig.Intake.D, RobotConfig.Intake.F));
                intakeMotor.setVelocity(RobotConfig.Intake.EJECT_SPEED);
            } catch (Exception ignored) {}
        }
    }

    /** Turns off intake motor. */
    public void stopIntake() {
        if (intakeMotor != null) {
            intakeMotor.setVelocity(0);
            intakeMotor.setPower(0);
        }
    }

    // =========================================================================
    // 4) DELAY HELPER
    // =========================================================================

    public boolean waitDelay(double delaySec, double runtime) {
        if (!actionInProgress) {
            actionTimerEndTime = runtime + delaySec;
            actionInProgress = true;
        }

        if (runtime >= actionTimerEndTime) {
            actionInProgress = false;
            return true;
        }
        return false;
    }

    public boolean waitDelay(double runtime) {
        return waitDelay(RobotConfig.SystemSettings.AUTON_WAIT_DELAY_SEC, runtime);
    }
}

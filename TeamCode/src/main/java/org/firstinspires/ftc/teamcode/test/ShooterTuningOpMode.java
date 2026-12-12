package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.RobotConfig;

/**
 * Advanced Shooter Tuning & Step Response OpMode.
 *
 * Controls:
 * - Y Button: Run manual run for JUST Pollen shooter.
 * - A Button: Run manual run for JUST Nector shooter.
 * - B Button: Stop both motors.
 * - X Button: Run automatic Step Input Test (0 -> Low Speed -> 0 -> High Speed -> Stop) for both.
 *
 * Panels Dashboard:
 * - Tune P, I, D, F, and Max Speeds live under RobotConfig.
 * - Monitor Target vs. Actual Velocity plots in real-time.
 */
@Configurable
@TeleOp(name = "Test: Shooter PIDF Step Tuner", group = "Test")
public class ShooterTuningOpMode extends OpMode {

    public static double STEP_TEST_LOW_SPEED = 800.0;
    public static double STEP_TEST_HIGH_SPEED = 2000.0;

    private DcMotorEx pollenShooter;
    private DcMotorEx nectorShooter;

    private boolean runningPollen = false;
    private boolean runningNector = false;
    private boolean runningStepTest = false;
    private final ElapsedTime stepTimer = new ElapsedTime();

    @Override
    public void init() {
        try {
            pollenShooter = hardwareMap.get(DcMotorEx.class, RobotConfig.PollenShooter.NAME);
            pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Pollen shooter not found");
        }

        try {
            nectorShooter = hardwareMap.get(DcMotorEx.class, RobotConfig.NectorShooter.NAME);
            nectorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            nectorShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            nectorShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Nector shooter not found");
        }

        telemetry.addLine("Shooter Step Tuner Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Gamepad Controls
        if (gamepad2.yWasPressed() || gamepad1.yWasPressed()) {
            runningPollen = true;
            runningNector = false;
            runningStepTest = false;
        }
        if (gamepad2.aWasPressed() || gamepad1.aWasPressed()) {
            runningNector = true;
            runningPollen = false;
            runningStepTest = false;
        }
        if (gamepad2.bWasPressed() || gamepad1.bWasPressed()) {
            runningPollen = false;
            runningNector = false;
            runningStepTest = false;
        }
        if (gamepad2.xWasPressed() || gamepad1.xWasPressed()) {
            runningStepTest = true;
            runningPollen = false;
            runningNector = false;
            stepTimer.reset();
        }

        double pollenTargetVel = 0;
        double nectorTargetVel = 0;

        if (runningPollen) {
            pollenTargetVel = RobotConfig.PollenShooter.MAX_SPEED;
            nectorTargetVel = 0;
        } else if (runningNector) {
            pollenTargetVel = 0;
            nectorTargetVel = RobotConfig.NectorShooter.MAX_SPEED;
        } else if (runningStepTest) {
            // Automatic Step Response Profile for both motors:
            // 0 - 3s: Low Speed (800 ticks/s)
            // 3 - 6s: Zero
            // 6 - 9s: High Speed (2000 ticks/s)
            // 9s+: Stop
            double t = stepTimer.seconds();
            if (t < 3.0) {
                pollenTargetVel = STEP_TEST_LOW_SPEED;
                nectorTargetVel = STEP_TEST_LOW_SPEED;
            } else if (t < 6.0) {
                pollenTargetVel = 0;
                nectorTargetVel = 0;
            } else if (t < 9.0) {
                pollenTargetVel = STEP_TEST_HIGH_SPEED;
                nectorTargetVel = STEP_TEST_HIGH_SPEED;
            } else {
                runningStepTest = false;
            }
        }

        // Apply Pollen Shooter
        if (pollenShooter != null) {
            pollenShooter.setDirection(RobotConfig.PollenShooter.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            pollenShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(RobotConfig.PollenShooter.P, RobotConfig.PollenShooter.I, RobotConfig.PollenShooter.D, RobotConfig.PollenShooter.F));
            pollenShooter.setVelocity(pollenTargetVel);
        }

        // Apply Nector Shooter
        if (nectorShooter != null) {
            nectorShooter.setDirection(RobotConfig.NectorShooter.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            nectorShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(RobotConfig.NectorShooter.P, RobotConfig.NectorShooter.I, RobotConfig.NectorShooter.D, RobotConfig.NectorShooter.F));
            nectorShooter.setVelocity(nectorTargetVel);
        }

        double pollenActual = pollenShooter != null ? pollenShooter.getVelocity() : 0;
        double nectorActual = nectorShooter != null ? Math.abs(nectorShooter.getVelocity()) : 0;

        // Push data to Panels telemetry / graph system
        try {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            panels.addData("Pollen Target", pollenTargetVel);
            panels.addData("Pollen Actual", pollenActual);
            panels.addData("Nector Target", nectorTargetVel);
            panels.addData("Nector Actual", nectorActual);
            panels.update(telemetry);
        } catch (Exception e) {
            telemetry.update();
        }

        // Telemetry for graphing and driver station
        String modeStr = "STOPPED";
        if (runningPollen) modeStr = "MANUAL POLLEN ONLY";
        else if (runningNector) modeStr = "MANUAL NECTOR ONLY";
        else if (runningStepTest) modeStr = String.format("STEP TEST (t=%.1fs)", stepTimer.seconds());

        telemetry.addData("Mode", modeStr);
        telemetry.addData("Pollen Target", pollenTargetVel);
        telemetry.addData("Pollen Actual", pollenActual);
        telemetry.addData("Pollen Error", pollenTargetVel - pollenActual);
        telemetry.addData("---", "-----------------------------");
        telemetry.addData("Nector Target", nectorTargetVel);
        telemetry.addData("Nector Actual", nectorActual);
        telemetry.addData("Nector Error", nectorTargetVel - nectorActual);
        telemetry.addData("Pollen PIDF", "P=%.1f I=%.1f D=%.1f F=%.1f", RobotConfig.PollenShooter.P, RobotConfig.PollenShooter.I, RobotConfig.PollenShooter.D, RobotConfig.PollenShooter.F);
        telemetry.addData("Nector PIDF", "P=%.1f I=%.1f D=%.1f F=%.1f", RobotConfig.NectorShooter.P, RobotConfig.NectorShooter.I, RobotConfig.NectorShooter.D, RobotConfig.NectorShooter.F);
    }

    @Override
    public void stop() {
        if (pollenShooter != null) pollenShooter.setVelocity(0);
        if (nectorShooter != null) nectorShooter.setVelocity(0);
    }
}

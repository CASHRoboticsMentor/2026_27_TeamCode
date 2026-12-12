package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/**
 * Standalone bench test for dual shooter motors: pollen_shooter and nector_shooter.
 *
 * Gamepad Controls:
 * - X button: Start both shooter motors.
 * - Y button: Stop both shooter motors.
 * - Dpad Up / Down: Increase / Decrease Nector Max Speed (+/- 50 ticks/sec).
 * - Dpad Right / Left: Increase / Decrease Pollen Max Speed (+/- 50 ticks/sec).
 *
 * Panels Dashboard Live Controls:
 * - POLLEN_SHOOTER_MAX_SPEED & NECTOR_SHOOTER_MAX_SPEED: Tune max speeds independently.
 * - POLLEN_SHOOTER_REVERSE & NECTOR_SHOOTER_REVERSE: Toggle directions independently.
 */
@Configurable
@TeleOp(name = "Test: Shooter Motor", group = "Test")
public class ShooterMotorTest extends OpMode {

    // Configurable motor names in Panels
    public static String POLLEN_SHOOTER_NAME = "pollen_shooter";
    public static String NECTOR_SHOOTER_NAME = "nector_shooter";

    // Configurable shooter speeds in Panels
    public static double POLLEN_SHOOTER_MAX_SPEED = 2000.0; // ticks/sec - editable in Panels
    public static double NECTOR_SHOOTER_MAX_SPEED = 2000.0; // ticks/sec - editable in Panels
    public static double VELOCITY_STEP = 50.0; // step size for Dpad adjustments

    // Independent direction toggles in Panels
    public static boolean POLLEN_SHOOTER_REVERSE = true;
    public static boolean NECTOR_SHOOTER_REVERSE = true;

    // Configurable state
    public static boolean shootersRunning = false;

    // PIDF tuning parameters for velocity control
    public static double P = 10.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 12.0;

    private DcMotorEx pollenShooter;
    private DcMotorEx nectorShooter;

    @Override
    public void init() {
        try {
            pollenShooter = hardwareMap.get(DcMotorEx.class, POLLEN_SHOOTER_NAME);
            pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Pollen shooter motor '%s' not found", POLLEN_SHOOTER_NAME);
        }

        try {
            nectorShooter = hardwareMap.get(DcMotorEx.class, NECTOR_SHOOTER_NAME);
            nectorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            nectorShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            nectorShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Nector shooter motor '%s' not found", NECTOR_SHOOTER_NAME);
        }

        telemetry.addLine("Dual Shooter Motor Test initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Gamepad X = Start, Y = Stop
        if (gamepad2.xWasPressed() || gamepad1.xWasPressed()) {
            shootersRunning = true;
        }
        if (gamepad2.yWasPressed() || gamepad1.yWasPressed()) {
            shootersRunning = false;
        }

        // Gamepad Dpad controls to adjust max speed during testing
        if (gamepad2.dpadUpWasPressed() || gamepad1.dpadUpWasPressed()) {
            NECTOR_SHOOTER_MAX_SPEED += VELOCITY_STEP;
        }
        if (gamepad2.dpadDownWasPressed() || gamepad1.dpadDownWasPressed()) {
            NECTOR_SHOOTER_MAX_SPEED = Math.max(0, NECTOR_SHOOTER_MAX_SPEED - VELOCITY_STEP);
        }
        if (gamepad2.dpadRightWasPressed() || gamepad1.dpadRightWasPressed()) {
            POLLEN_SHOOTER_MAX_SPEED += VELOCITY_STEP;
        }
        if (gamepad2.dpadLeftWasPressed() || gamepad1.dpadLeftWasPressed()) {
            POLLEN_SHOOTER_MAX_SPEED = Math.max(0, POLLEN_SHOOTER_MAX_SPEED - VELOCITY_STEP);
        }

        // --- Pollen Shooter Execution & Telemetry ---
        double pollenCommandVel = shootersRunning ? POLLEN_SHOOTER_MAX_SPEED : 0;
        if (pollenShooter != null) {
            pollenShooter.setDirection(POLLEN_SHOOTER_REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            pollenShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
            pollenShooter.setVelocity(pollenCommandVel);
        }

        // --- Nector Shooter Execution & Telemetry ---
        double nectorCommandVel = shootersRunning ? NECTOR_SHOOTER_MAX_SPEED : 0;
        if (nectorShooter != null) {
            nectorShooter.setDirection(NECTOR_SHOOTER_REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            nectorShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
            nectorShooter.setVelocity(nectorCommandVel);
        }

        // --- Detailed Troubleshooting Telemetry ---
        telemetry.addLine("=== NECTOR MOTOR TROUBLESHOOTING ===");
        telemetry.addData("Nector Motor Connected", (nectorShooter != null) ? "YES" : "NO - NOT FOUND!");
        telemetry.addData("Nector Target Setting (Panels/Dpad)", NECTOR_SHOOTER_MAX_SPEED);
        telemetry.addData("Nector Command Velocity Applied", nectorCommandVel);
        if (nectorShooter != null) {
            telemetry.addData("Nector Raw Actual Velocity", nectorShooter.getVelocity());
            telemetry.addData("Nector Abs Actual Velocity", Math.abs(nectorShooter.getVelocity()));
            telemetry.addData("Nector Motor Power", "%.2f", nectorShooter.getPower());
            telemetry.addData("Nector Motor Direction", NECTOR_SHOOTER_REVERSE ? "REVERSE" : "FORWARD");
        }

        telemetry.addLine("=== POLLEN MOTOR TROUBLESHOOTING ===");
        telemetry.addData("Pollen Target Setting", POLLEN_SHOOTER_MAX_SPEED);
        if (pollenShooter != null) {
            telemetry.addData("Pollen Actual Velocity", pollenShooter.getVelocity());
            telemetry.addData("Pollen Motor Power", "%.2f", pollenShooter.getPower());
        }

        telemetry.addLine("=== GENERAL STATUS ===");
        telemetry.addData("Shooters Running (X=Start, Y=Stop)", shootersRunning);
        telemetry.addData("PIDF Constants", "P=%.1f I=%.1f D=%.1f F=%.1f", P, I, D, F);
        telemetry.addLine("Gamepad Dpad: UP/DOWN=Nector Speed (+/-50), LEFT/RIGHT=Pollen Speed (+/-50)");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (pollenShooter != null) pollenShooter.setVelocity(0);
        if (nectorShooter != null) nectorShooter.setVelocity(0);
    }
}

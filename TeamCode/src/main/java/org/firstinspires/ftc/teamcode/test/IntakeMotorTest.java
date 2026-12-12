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

/**
 * Simplified standalone bench test for the intake motor, matching ShooterMotorTest style.
 *
 * Gamepad Controls:
 * - X button: Start intake motor.
 * - Y button: Stop intake motor.
 *
 * Panels Dashboard Live Controls:
 * - INTAKE_MAX_SPEED: Tune speed live.
 * - REVERSE_DIRECTION: Toggle motor direction.
 */
@Configurable
@TeleOp(name = "Test: Intake Motor", group = "Test")
public class IntakeMotorTest extends OpMode {

    public static String MOTOR_NAME = "intake";
    public static double INTAKE_MAX_SPEED = 1500.0;
    public static boolean REVERSE_DIRECTION = false;
    public static boolean intakeRunning = false;

    public static double P = 10.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 12.0;

    private DcMotorEx intakeMotor;

    @Override
    public void init() {
        try {
            intakeMotor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Intake motor '%s' not found", MOTOR_NAME);
        }

        telemetry.addLine("Intake Motor Test Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad2.xWasPressed() || gamepad1.xWasPressed()) {
            intakeRunning = true;
        }
        if (gamepad2.yWasPressed() || gamepad1.yWasPressed()) {
            intakeRunning = false;
        }

        double targetVel = intakeRunning ? INTAKE_MAX_SPEED : 0;

        if (intakeMotor != null) {
            intakeMotor.setDirection(REVERSE_DIRECTION ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            intakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
            intakeMotor.setVelocity(targetVel);
        }

        double actualVel = intakeMotor != null ? intakeMotor.getVelocity() : 0;
        double actualPower = intakeMotor != null ? intakeMotor.getPower() : 0;

        // Push plotting data to Panels Graph & Telemetry system
        try {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            panels.addData("Intake Target", targetVel);
            panels.addData("Intake Actual", actualVel);
            panels.addData("Intake Error", targetVel - actualVel);
            panels.addData("Intake Power", actualPower);
            panels.update(telemetry);
        } catch (Exception e) {
            telemetry.update();
        }

        telemetry.addData("Intake Running (X=Start, Y=Stop)", intakeRunning);
        telemetry.addData("Target Velocity", targetVel);
        telemetry.addData("Actual Velocity", actualVel);
        telemetry.addData("Actual Power", actualPower);
        telemetry.addData("PIDF", "P=%.1f I=%.1f D=%.1f F=%.1f", P, I, D, F);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (intakeMotor != null) {
            intakeMotor.setVelocity(0);
            intakeMotor.setPower(0);
        }
    }
}

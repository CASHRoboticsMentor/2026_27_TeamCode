package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.RobotConfig;

/**
 * Standalone bench test for pollen_servo and nector_servo using continuous repeating cycle mode.
 *
 * Gamepad 2 Triggers: Holding down Left or Right trigger causes the respective servo
 * to continuously cycle back and forth between center (150°) and target position.
 */
@Configurable
@TeleOp(name = "Test: Pollen & Nector Servos", group = "Test")
public class SensorMotorServoTest extends OpMode {

    private Servo pollenServo;
    private Servo nectorServo;

    // Continuous Repeating Servo Cycle State Variables
    private boolean pollenCyclingContinuous = false;
    private double pollenCycleTimer = 0;
    private boolean pollenTargetState = false;

    private boolean nectorCyclingContinuous = false;
    private double nectorCycleTimer = 0;
    private boolean nectorTargetState = false;

    @Override
    public void init() {
        try {
            pollenServo = hardwareMap.get(Servo.class, RobotConfig.PollenServo.NAME);
            pollenServo.setPosition(centerDegreesToCommand());
        } catch (Exception e) {
            telemetry.addData("Warning", "Pollen servo not found");
        }

        try {
            nectorServo = hardwareMap.get(Servo.class, RobotConfig.NectorServo.NAME);
            nectorServo.setPosition(centerDegreesToCommand());
        } catch (Exception e) {
            telemetry.addData("Warning", "Nector servo not found");
        }

        telemetry.addLine("Pollen & Nector Continuous Servo Test Initialized");
        telemetry.update();
    }

    private double centerDegreesToCommand() {
        return RobotConfig.SystemSettings.SERVO_CENTER_DEG / RobotConfig.SystemSettings.SERVO_TOTAL_RANGE_DEG;
    }

    private double centerRelativeDegreesToCommand(double relativeDegrees, boolean isCCW) {
        double absoluteDegrees = isCCW ? (RobotConfig.SystemSettings.SERVO_CENTER_DEG + relativeDegrees) : (RobotConfig.SystemSettings.SERVO_CENTER_DEG - relativeDegrees);
        return Math.max(0.0, Math.min(1.0, absoluteDegrees / RobotConfig.SystemSettings.SERVO_TOTAL_RANGE_DEG));
    }

    @Override
    public void loop() {
        boolean leftTriggerPressed = gamepad2.left_trigger > 0.1 || gamepad1.left_trigger > 0.1;
        boolean rightTriggerPressed = gamepad2.right_trigger > 0.1 || gamepad1.right_trigger > 0.1;

        // Pollen Servo Continuous Cycle
        if (pollenServo != null) {
            if (leftTriggerPressed) {
                if (!pollenCyclingContinuous) {
                    pollenCyclingContinuous = true;
                    pollenTargetState = true;
                    pollenCycleTimer = getRuntime() + RobotConfig.PollenServo.FIRE_TIME_SEC;
                } else if (getRuntime() >= pollenCycleTimer) {
                    pollenTargetState = !pollenTargetState;
                    pollenCycleTimer = getRuntime() + RobotConfig.PollenServo.FIRE_TIME_SEC;
                }

                double command = pollenTargetState ?
                        centerRelativeDegreesToCommand(RobotConfig.PollenServo.RELATIVE_DEG, RobotConfig.PollenServo.CCW) :
                        centerDegreesToCommand();
                pollenServo.setPosition(command);
            } else {
                pollenCyclingContinuous = false;
                pollenTargetState = false;
                pollenServo.setPosition(centerDegreesToCommand());
            }
            telemetry.addData("Pollen Cycling", pollenCyclingContinuous);
        }

        // Nector Servo Continuous Cycle
        if (nectorServo != null) {
            if (rightTriggerPressed) {
                if (!nectorCyclingContinuous) {
                    nectorCyclingContinuous = true;
                    nectorTargetState = true;
                    nectorCycleTimer = getRuntime() + RobotConfig.NectorServo.FIRE_TIME_SEC;
                } else if (getRuntime() >= nectorCycleTimer) {
                    nectorTargetState = !nectorTargetState;
                    nectorCycleTimer = getRuntime() + RobotConfig.NectorServo.FIRE_TIME_SEC;
                }

                double command = nectorTargetState ?
                        centerRelativeDegreesToCommand(RobotConfig.NectorServo.RELATIVE_DEG, RobotConfig.NectorServo.CCW) :
                        centerDegreesToCommand();
                nectorServo.setPosition(command);
            } else {
                nectorCyclingContinuous = false;
                nectorTargetState = false;
                nectorServo.setPosition(centerDegreesToCommand());
            }
            telemetry.addData("Nector Cycling", nectorCyclingContinuous);
        }

        telemetry.addData("Left Trigger (Pollen)", leftTriggerPressed);
        telemetry.addData("Right Trigger (Nector)", rightTriggerPressed);
        telemetry.update();
    }
}

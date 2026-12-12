package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.RobotConfig;

/**
 * Standard robot-centric driving TeleOp with intake, dual shooter, and continuous repeating servo control.
 * Servos continuously cycle between center and target position while triggers are held down.
 * Streams live telemetry and robot pose to Panels field visualizer.
 */
@Configurable
@TeleOp(name = "TeleOp: Robot Centric", group = "Competition")
public class RobotCentricTeleOp extends OpMode {

    private Follower follower;
    private DcMotorEx intakeMotor;
    private DcMotorEx pollenShooter;
    private DcMotorEx nectorShooter;
    private Servo pollenServo;
    private Servo nectorServo;

    // Continuous Repeating Servo Cycle State Variables
    private boolean pollenCyclingContinuous = false;
    private double pollenCycleTimer = 0;
    private boolean pollenTargetState = false; // false = at center, true = at target angle

    private boolean nectorCyclingContinuous = false;
    private double nectorCycleTimer = 0;
    private boolean nectorTargetState = false; // false = at center, true = at target angle

    @Override
    public void init() {
        try {
            follower = Constants.create(hardwareMap);
        } catch (Exception e) {
            telemetry.addData("Warning", "Follower initialization skipped until Constants.create() is set up");
        }

        try {
            intakeMotor = hardwareMap.get(DcMotorEx.class, RobotConfig.Intake.NAME);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Intake motor '%s' not found", RobotConfig.Intake.NAME);
        }

        try {
            pollenShooter = hardwareMap.get(DcMotorEx.class, RobotConfig.PollenShooter.NAME);
            pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Pollen shooter motor '%s' not found", RobotConfig.PollenShooter.NAME);
        }

        try {
            nectorShooter = hardwareMap.get(DcMotorEx.class, RobotConfig.NectorShooter.NAME);
            nectorShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            nectorShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            nectorShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            telemetry.addData("Warning", "Nector shooter motor '%s' not found", RobotConfig.NectorShooter.NAME);
        }

        try {
            pollenServo = hardwareMap.get(Servo.class, RobotConfig.PollenServo.NAME);
            pollenServo.setPosition(centerDegreesToCommand());
        } catch (Exception e) {
            telemetry.addData("Warning", "Pollen servo '%s' not found", RobotConfig.PollenServo.NAME);
        }

        try {
            nectorServo = hardwareMap.get(Servo.class, RobotConfig.NectorServo.NAME);
            nectorServo.setPosition(centerDegreesToCommand());
        } catch (Exception e) {
            telemetry.addData("Warning", "Nector servo '%s' not found", RobotConfig.NectorServo.NAME);
        }

        telemetry.addLine("Robot Centric TeleOp initialized with Panels Field Streaming");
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
    public void start() {
        if (follower != null) {
            if (OpModeStorage.autonomousEndPose.x() == 0 && OpModeStorage.autonomousEndPose.y() == 0) {
                // Default to Auto Garden starting location (60.0, 11.0, -90°) if Autonomous wasn't run first
                OpModeStorage.autonomousEndPose = new Pose(60.0, 11.0, Math.toRadians(-90));
            }
            follower.setPose(OpModeStorage.autonomousEndPose);
            follower.update();
        }
    }

    @Override
    public void loop() {
        // --- Drivetrain Control (Gamepad 1) ---
        if (gamepad1.leftBumperWasPressed()) {
            RobotConfig.Drivetrain.slowMode = !RobotConfig.Drivetrain.slowMode;
        }
        double speed = RobotConfig.Drivetrain.slowMode ? RobotConfig.Drivetrain.SLOW_SPEED : RobotConfig.Drivetrain.NORMAL_SPEED;

        double forward = -gamepad1.left_stick_y * speed;
        double lateral = -gamepad1.left_stick_x * speed;
        double turn = -gamepad1.right_stick_x * speed;

        if (follower != null) {
            follower.manual(forward, lateral, turn);
            follower.update();
        }

        // --- Intake Motor Control (Gamepad 2 Left Stick) ---
        if (intakeMotor != null) {
            double stickY = -gamepad2.left_stick_y;
            intakeMotor.setDirection(RobotConfig.Intake.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            intakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(RobotConfig.Intake.P, RobotConfig.Intake.I, RobotConfig.Intake.D, RobotConfig.Intake.F));

            double targetVelocity;
            if (Math.abs(stickY) >= 0.05) {
                double maxSpeed = stickY < 0 ? RobotConfig.Intake.INTAKE_SPEED : RobotConfig.Intake.EJECT_SPEED;
                targetVelocity = -stickY * maxSpeed;
            } else {
                targetVelocity = 0;
            }
            intakeMotor.setVelocity(targetVelocity);
            telemetry.addData("Intake Target Velocity", targetVelocity);
            telemetry.addData("Intake Actual Velocity", intakeMotor.getVelocity());
        }

        // --- Shooter Motors Control (Gamepad 2 X = Start, Y = Stop) ---
        if (gamepad2.xWasPressed()) {
            RobotConfig.SystemSettings.shootersRunning = true;
        }
        if (gamepad2.yWasPressed()) {
            RobotConfig.SystemSettings.shootersRunning = false;
        }

        if (pollenShooter != null) {
            pollenShooter.setDirection(RobotConfig.PollenShooter.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            pollenShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(RobotConfig.PollenShooter.P, RobotConfig.PollenShooter.I, RobotConfig.PollenShooter.D, RobotConfig.PollenShooter.F));
            pollenShooter.setVelocity(RobotConfig.SystemSettings.shootersRunning ? RobotConfig.PollenShooter.MAX_SPEED : 0);
            telemetry.addData("Pollen Shooter Speed", pollenShooter.getVelocity());
        }

        if (nectorShooter != null) {
            nectorShooter.setDirection(RobotConfig.NectorShooter.REVERSE ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            nectorShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(RobotConfig.NectorShooter.P, RobotConfig.NectorShooter.I, RobotConfig.NectorShooter.D, RobotConfig.NectorShooter.F));
            nectorShooter.setVelocity(RobotConfig.SystemSettings.shootersRunning ? RobotConfig.NectorShooter.MAX_SPEED : 0);
            telemetry.addData("Nector Shooter Speed", Math.abs(nectorShooter.getVelocity()));
        }

        // --- Dual Servo Continuous Repeating Cycle Controls (Gamepad 2 Triggers) ---
        boolean leftTriggerPressed = gamepad2.left_trigger > 0.1;
        boolean rightTriggerPressed = gamepad2.right_trigger > 0.1;

        // Pollen Servo Continuous Cycle
        if (pollenServo != null) {
            if (leftTriggerPressed) {
                if (!pollenCyclingContinuous) {
                    pollenCyclingContinuous = true;
                    pollenTargetState = true; // Start by going to target
                    pollenCycleTimer = getRuntime() + RobotConfig.PollenServo.FIRE_TIME_SEC;
                } else if (getRuntime() >= pollenCycleTimer) {
                    pollenTargetState = !pollenTargetState; // Toggle between target and center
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
                    nectorTargetState = true; // Start by going to target
                    nectorCycleTimer = getRuntime() + RobotConfig.NectorServo.FIRE_TIME_SEC;
                } else if (getRuntime() >= nectorCycleTimer) {
                    nectorTargetState = !nectorTargetState; // Toggle between target and center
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

        Pose robotPose = follower != null ? follower.pose() : new Pose(0, 0, 0);

        // Stream pose data to Panels telemetry / field visualizer
        try {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            panels.addData("x", robotPose.x());
            panels.addData("X", robotPose.x());
            panels.addData("y", robotPose.y());
            panels.addData("Y", robotPose.y());
            panels.addData("heading", robotPose.heading());
            panels.addData("Heading", robotPose.heading());
            panels.update(telemetry);
        } catch (Exception ignored) {}

        telemetry.addData("Shooters Running (G2 X=Start, Y=Stop)", RobotConfig.SystemSettings.shootersRunning);
        telemetry.addData("Slow Mode", RobotConfig.Drivetrain.slowMode ? "ON" : "off");
        telemetry.addData("X", robotPose.x());
        telemetry.addData("Y", robotPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(robotPose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (intakeMotor != null) intakeMotor.setVelocity(0);
        if (pollenShooter != null) pollenShooter.setVelocity(0);
        if (nectorShooter != null) nectorShooter.setVelocity(0);
    }
}

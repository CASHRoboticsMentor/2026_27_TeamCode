package com.turtletracerlib.pathing;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.AutonomousActions;
import org.firstinspires.ftc.teamcode.pedro.RobotConfig;

import java.util.HashMap;
import java.util.Map;
import java.util.function.DoubleSupplier;

/**
 * Registry for named autonomous commands used by Turtle Tracer generated code.
 * Binds robot hardware and mechanism actions to Turtle Tracer event names.
 */
public class NamedCommands {
    private static final Map<String, Runnable> commands = new HashMap<>();
    private static final AutonomousActions actions = new AutonomousActions();
    private static DoubleSupplier runtimeSupplier = () -> 0.0;

    public static void bindHardware(HardwareMap hardwareMap, DoubleSupplier runtime) {
        if (hardwareMap == null) return;
        if (runtime != null) runtimeSupplier = runtime;

        try {
            DcMotorEx intake = null, pollenShooter = null, nectorShooter = null;
            Servo pollenServo = null, nectorServo = null;

            try { intake = hardwareMap.get(DcMotorEx.class, RobotConfig.Intake.NAME); } catch (Exception ignored) {}
            try { pollenShooter = hardwareMap.get(DcMotorEx.class, RobotConfig.PollenShooter.NAME); } catch (Exception ignored) {}
            try { nectorShooter = hardwareMap.get(DcMotorEx.class, RobotConfig.NectorShooter.NAME); } catch (Exception ignored) {}
            try { pollenServo = hardwareMap.get(Servo.class, RobotConfig.PollenServo.NAME); } catch (Exception ignored) {}
            try { nectorServo = hardwareMap.get(Servo.class, RobotConfig.NectorServo.NAME); } catch (Exception ignored) {}

            actions.init(intake, pollenShooter, nectorShooter, pollenServo, nectorServo);

            // Auto-bind standard action names
            registerCommand("startBothShooters", actions::startBothShooters);
            registerCommand("startPollenShooter", actions::startPollenShooter);
            registerCommand("startNectorShooter", actions::startNectorShooter);
            registerCommand("stopShooterMotors", actions::stopShooterMotors);
            registerCommand("stopPollenShooter", actions::stopPollenShooter);
            registerCommand("stopNectorShooter", actions::stopNectorShooter);

            // Servo firing actions (Triggers servo rotation & sets background auto-reset)
            registerCommand("fireBothServos", () -> {
                actions.triggerPollenServo(RobotConfig.PollenServo.FIRE_TIME_SEC);
                actions.triggerNectorServo(RobotConfig.NectorServo.FIRE_TIME_SEC);
            });
            registerCommand("firePollen", () -> actions.triggerPollenServo(RobotConfig.PollenServo.FIRE_TIME_SEC));
            registerCommand("fireNector", () -> actions.triggerNectorServo(RobotConfig.NectorServo.FIRE_TIME_SEC));
            registerCommand("fireMulti", () -> actions.startMultiFire(RobotConfig.SystemSettings.AUTON_FIRE_COUNT));

            // Intake actions
            registerCommand("captureElements", actions::captureElements);
            registerCommand("spitOutElements", actions::spitOutElements);
            registerCommand("stopIntake", actions::stopIntake);
        } catch (Exception ignored) {}
    }

    public static void bindHardware(HardwareMap hardwareMap) {
        bindHardware(hardwareMap, () -> 0.0);
    }

    public static void registerCommand(String name, Runnable command) {
        commands.put(name, command);
    }

    public static Runnable getCommand(String name) {
        return () -> runCommandByName(name);
    }

    public static void updateActions() {
        if (actions != null) {
            actions.update();
        }
    }

    public static void fireMulti(int count) {
        if (actions != null) {
            actions.startMultiFire(count);
        }
    }

    public static void runCommandByName(String name) {
        Runnable cmd = commands.get(name);
        if (cmd != null) {
            cmd.run();
        }
    }
}

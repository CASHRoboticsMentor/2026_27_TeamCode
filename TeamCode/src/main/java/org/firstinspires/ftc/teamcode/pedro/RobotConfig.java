package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Centralized Robot Configuration page for Panels dashboard.
 * Uses nested @Configurable static classes to render dedicated sub-headings/cards for each mechanism.
 */
@Configurable
public class RobotConfig {

    // =========================================================================
    // 1) POLLEN SHOOTER & SERVO SUB-HEADINGS
    // =========================================================================

    @Configurable
    public static class PollenShooter {
        public static String NAME = "pollen_shooter";
        public static double MAX_SPEED = 1950.0; // ticks/sec
        public static boolean REVERSE = true;
        public static double P = 60;
        public static double I = .1;
        public static double D = 0.0;
        public static double F = 12;
    }

    @Configurable
    public static class PollenServo {
        public static String NAME = "pollen_servo";
        public static double RELATIVE_DEG = 90.0; // degrees from 150° center
        public static boolean CCW = false;         // true = CCW, false = CW
        public static double FIRE_TIME_SEC = 0.3;  // fire duration timer
    }

    // =========================================================================
    // 2) NECTOR SHOOTER & SERVO SUB-HEADINGS
    // =========================================================================

    @Configurable
    public static class NectorShooter {
        public static String NAME = "nector_shooter";
        public static double MAX_SPEED = 1950.0; // ticks/sec
        public static boolean REVERSE = true;
        public static double P = 55;
        public static double I = 0.0001;
        public static double D = 0.0;
        public static double F = 11.0;
    }

    @Configurable
    public static class NectorServo {
        public static String NAME = "nector_servo";
        public static double RELATIVE_DEG = 90.0; // degrees from 150° center
        public static boolean CCW = false;         // true = CCW, false = CW
        public static double FIRE_TIME_SEC = 0.5;  // fire duration timer
    }

    // =========================================================================
    // 3) INTAKE SUB-HEADING
    // =========================================================================

    @Configurable
    public static class Intake {
        public static String NAME = "intake";
        public static double INTAKE_SPEED = 1000; // ticks/sec
        public static double EJECT_SPEED = 1000;  // ticks/sec
        public static boolean REVERSE = false;
        public static double P = 20;
        public static double I = .0;
        public static double D = 0.0;
        public static double F = 14;
    }

    // =========================================================================
    // 4) DRIVETRAIN & SYSTEM SUB-HEADINGS
    // =========================================================================

    @Configurable
    public static class Drivetrain {
        public static double NORMAL_SPEED = 1.0;
        public static double SLOW_SPEED = 0.4;
        public static boolean slowMode = false;
    }

    @Configurable
    public static class SystemSettings {
        public static double SERVO_CENTER_DEG = 150.0;
        public static double SERVO_TOTAL_RANGE_DEG = 300.0;
        public static double SHOOTER_SPINUP_TIME_SEC = 1.5;
        public static double AUTON_WAIT_DELAY_SEC = 4.0;
        public static int AUTON_FIRE_COUNT = 4;                 // Number of times to repeat firing in auton
        public static double AUTON_BETWEEN_FIRE_PAUSE_SEC = .75; // Pause between repeat fires
        public static boolean shootersRunning = false;
    }

    @Configurable
    public static class AutonomousSettings {
        public static double PATH_MAX_VELOCITY = 25; // Max velocity constraint for autonomous paths (inches/sec)
    }

    @Configurable
    public static class RedAllianceTargets {
        public static double GARDEN_TARGET_X = 55.0;
        public static double GARDEN_TARGET_Y = 52.9;
        public static double FLOWER_TARGET_X = 65.0;
        public static double FLOWER_TARGET_Y = 88.7;
        public static double AUTO_AIM_P = 1.0; // Heading alignment gain
    }
}

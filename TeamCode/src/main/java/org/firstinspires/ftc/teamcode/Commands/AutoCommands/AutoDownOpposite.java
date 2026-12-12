/* ============================================================= *
 *                 Turtle Tracer — Auto-Generated                *
 *                                                               *
 *  Version: 2.7.1.                                              *
 *  Copyright (c) 2026 Matthew Allen                             *
 *                                                               *
 *  THIS FILE IS AUTO-GENERATED — DO NOT EDIT MANUALLY.          *
 *  Changes will be overwritten when regenerated.                *
 * ============================================================= */

package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.turtletracerlib.pathing.NamedCommands;
import com.turtletracerlib.pathing.ProgressTracker;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.RobotConfig;

@Autonomous(name = "AutoGardenShootOpposite", group = "Autonomous")
@Disabled
@Configurable // Panels
public class AutoDownOpposite extends OpMode {

    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    public Follower follower; // Pathing follower instance
    private final PoseFactory p = PoseFactory.degrees();
    private ProgressTracker tracker; // Progress tracker instance for event markers
    private int pathState; // Current autonomous path state (state machine)
    private ElapsedTime pathTimer; // Timer for path state machine
    private Paths paths; // Paths defined in the Paths class

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        // ...
        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);

        follower = Constants.create(hardwareMap);
        follower.setPose(p.of(60.000, 11.000, -90.000));

        pathTimer = new ElapsedTime();
        paths = new Paths(follower); // Build paths

        tracker = new ProgressTracker(follower, telemetry);
    }

    @Override
    public void loop() {
        follower.update(); // Update follower
        tracker.update(); // Update tracker
        pathState = autonomousPathUpdate(); // Update autonomous state machine

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("X", follower.pose().x());
        panelsTelemetry.debug("Y", follower.pose().y());
        panelsTelemetry.debug("Heading", follower.pose().heading());
        panelsTelemetry.update(telemetry);
    }

    public static class Paths {

        private static final PoseFactory p = PoseFactory.degrees();
        public Path DriveToShoot;
        public Path TravelToCorner;
        public Path TravelToCapturePollen;
        public Path TravelToOpposite;
        public Path TravelToPark;

        public Paths(Follower follower) {
            // Max speeds are set through Constants.foresightConfig (Pedro's "Modifying Constants").
            // If the build fails with "cannot find symbol ... foresightConfig", your Constants class needs a public static ForesightConfig foresightConfig that your Follower is built from.
            DriveToShoot = curve(
                    p.of(60.000, 11.000, 0.0),
                    p.of(2.304, 35.309, 0.0),
                    p.of(33.120, 121.764, 0.0)
            ).linear(Math.toRadians(-90), Math.toRadians(134));

            TravelToCorner = curve(
                    p.of(33.120, 121.764, 0.0),
                    p.of(25.550, 76.595, 0.0),
                    p.of(29.780, 12.402, 0.0)
            ).linear(Math.toRadians(135), Math.toRadians(180));

            TravelToCapturePollen = line(
                    p.of(29.780, 12.402, 0.0),
                    p.of(14.740, 11.000, 0.0)
            )
                    .linear(Math.toRadians(180), Math.toRadians(180))
                    .with(Constants.foresightConfig.maxVelocityConstraint.at(RobotConfig.AutonomousSettings.PATH_MAX_VELOCITY));

            TravelToOpposite = curve(
                    p.of(14.740, 11.000, 0.0),
                    p.of(17.521, 57.895, 0.0),
                    p.of(14.835, 20.274, 0.0),
                    p.of(33.120, 121.764, 0.0)
            ).linear(Math.toRadians(180), Math.toRadians(134));

            TravelToPark = curve(
                    p.of(33.120, 121.764, 0.0),
                    p.of(25.261, 94.317, 0.0),
                    p.of(12.640, 88.855, 0.0)
            ).linear(Math.toRadians(134), Math.toRadians(-90));
        }
    }

    public int autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.follow(paths.DriveToShoot);
                tracker.clearPathEvents();
                tracker.onParametric(
                        0,
                        0.480,
                        NamedCommands.getCommand("startPollenShooter")
                );
                tracker.setCurrentPath(paths.DriveToShoot);
                setPathState(1);
                break;
            case 1:
                if (!follower.isBusy()) {
                    setPathState(2);
                }
                break;
            case 2:
                setPathState(3);
                break;
            case 3:
                if (pathTimer.seconds() < 0.05) { // Run once on entry
                    NamedCommands.fireMulti(4); // <--- Pass any number of fires here!
                }
                if (pathTimer.milliseconds() > 4000) {
                    setPathState(4);
                }
                break;
            case 4:
                follower.follow(paths.TravelToCorner);
                tracker.clearPathEvents();
                tracker.setCurrentPath(paths.TravelToCorner);
                setPathState(5);
                break;
            case 5:
                if (!follower.isBusy()) {
                    setPathState(6);
                }
                break;
            case 6:
                follower.follow(paths.TravelToCapturePollen);
                tracker.clearPathEvents();
                tracker.onParametric(
                        0,
                        0.060,
                        NamedCommands.getCommand("captureElements")
                );
                tracker.setCurrentPath(paths.TravelToCapturePollen);
                setPathState(7);
                break;
            case 7:
                if (!follower.isBusy()) {
                    setPathState(8);
                }
                break;
            case 8:
                setPathState(9);
                break;
            case 9:
                if (pathTimer.milliseconds() > 1000) {
                    setPathState(10);
                }
                break;
            case 10:
                follower.follow(paths.TravelToOpposite);
                tracker.clearPathEvents();
                tracker.onParametric(
                        0,
                        0.510,
                        NamedCommands.getCommand("startPollenShooter")
                );
                tracker.onParametric(0, 0.053, NamedCommands.getCommand("stopIntake"));
                tracker.setCurrentPath(paths.TravelToOpposite);
                setPathState(11);
                break;
            case 11:
                if (!follower.isBusy()) {
                    setPathState(12);
                }
                break;
            case 12:
                setPathState(13);
                break;
            case 13:
                if (pathTimer.seconds() < 0.05) { // Run once on entry
                    NamedCommands.fireMulti(4); // <--- Pass any number of fires here!
                }
                if (pathTimer.milliseconds() > 4000) {
                    setPathState(14);
                }
                break;
            case 14:
                follower.follow(paths.TravelToPark);
                tracker.clearPathEvents();
                tracker.onParametric(0, 0.500, NamedCommands.getCommand("stopIntake"));
                tracker.onParametric(
                        0,
                        0.500,
                        NamedCommands.getCommand("stopPollenShooter")
                );
                tracker.setCurrentPath(paths.TravelToPark);
                setPathState(15);
                break;
            case 15:
                if (!follower.isBusy()) {
                    setPathState(16);
                }
                break;
            case 16:
                requestOpModeStop();
                pathState = -1;
                break;
        }
        return pathState;
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.reset();
    }
}

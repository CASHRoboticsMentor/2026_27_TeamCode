/* ============================================================= *
 *                 Turtle Tracer — Auto-Generated                *
 *                                                               *
 *  Version: 2.7.0.                                              *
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
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.turtletracerlib.pathing.NamedCommands;
import com.turtletracerlib.pathing.ProgressTracker;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoFlower", group = "Autonomous")
@Configurable // Panels
public class AutoFlower extends OpMode {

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
    follower.setPose(p.of(60.000, 133.500, 90.000));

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
    public Path line2;

    public Paths(Follower follower) {
      DriveToShoot = line(
              p.of(60.000, 133.500, 0.0),
              p.of(60.000, 128.308, 0.0)
      ).linear(Math.toRadians(90), Math.toRadians(90));

      line2 = curve(
              p.of(60.000, 128.308, 0.0),
              p.of(53.979, 110.556, 0.0),
              p.of(11.828, 124.879, 0.0)
      ).linear(Math.toRadians(90), Math.toRadians(90));
    }
  }

  public int autonomousPathUpdate() {
    switch (pathState) {
      case 0:
        follower.follow(paths.DriveToShoot);
        tracker.clearPathEvents();
        tracker.onParametric(
                0,
                1.000,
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
        if (pathTimer.milliseconds() > 16000) {
          setPathState(4);
        }
        break;
      case 4:
        setPathState(5);
        break;
      case 5:
        if (pathTimer.seconds() < 0.05) { // Run once on entry
          NamedCommands.fireMulti(4); // <--- Pass any number of fires here!
        }
        if (pathTimer.milliseconds() > 4000) {
          setPathState(6);
        }
        break;
      case 6:
        follower.follow(paths.line2);
        tracker.clearPathEvents();
        tracker.setCurrentPath(paths.line2);
        setPathState(7);
        break;
      case 7:
        if (!follower.isBusy()) {
          setPathState(8);
        }
        break;
      case 8:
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

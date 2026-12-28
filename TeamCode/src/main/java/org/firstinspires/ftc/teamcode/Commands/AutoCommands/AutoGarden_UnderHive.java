/* ============================================================= *
 *                 Turtle Tracer — Auto-Generated                *
 *                                                               *
 *  Version: 2.7.2.                                              *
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
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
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

@Autonomous(name = "AutoGarden_UnderHive", group = "Autonomous")
@Configurable // Panels
public class AutoGarden_UnderHive extends OpMode {

  public Follower follower; // Pathing follower instance
  private final PoseFactory p = PoseFactory.degrees();
  private ProgressTracker tracker; // Progress tracker instance for event markers
  private int pathState; // Current autonomous path state (state machine)
  private ElapsedTime pathTimer; // Timer for path state machine
  private Paths paths; // Paths defined in the Paths class

  @Override
  public void init() {
    telemetry = new JoinedTelemetry(
            telemetry,
            PanelsTelemetry.INSTANCE.getFtcTelemetry()
    );
    telemetry.addData("Status", "Initialized");
    telemetry.update();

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

    // Log values to Driver Station
    telemetry.addData("Path State", pathState);
    telemetry.addData("X", follower.pose().x());
    telemetry.addData("Y", follower.pose().y());
    telemetry.addData("Heading", follower.pose().heading());
    telemetry.update();
  }

  public static class Paths {

    private static final PoseFactory p = PoseFactory.degrees();
    public Path DriveToShoot;
    public Path DriveToGarden;
    public Path line3;
    public Path line4;
    public Path TravelToPark;

    public Paths(Follower follower) {
      // Max speeds are set through Constants.foresightConfig (Pedro's "Modifying Constants").
      // If the build fails with "cannot find symbol ... foresightConfig", your Constants class needs a public static ForesightConfig foresightConfig that your Follower is built from.
      DriveToShoot = line(p.of(60.000, 11.000, 0.0), p.of(60.000, 15.145, 0.0))
              .linear(Math.toRadians(-90), Math.toRadians(-90))
              .with(Constants.foresightConfig.maxVelocityConstraint.at(50.0));

      DriveToGarden = curve(
              p.of(60.000, 15.145, 0.0),
              p.of(38.867, 20.205, 0.0),
              p.of(31.800, 14.140, 0.0)
      ).linear(Math.toRadians(-90), Math.toRadians(170));

      line3 = line(p.of(31.800, 14.140, 0.0), p.of(11.000, 10.000, 0.0))
              .linear(Math.toRadians(170), Math.toRadians(180))
              .with(Constants.foresightConfig.maxVelocityConstraint.at(25.0));

      line4 = path(
              curve(
                      p.of(11.000, 10.000, 0.0),
                      p.of(60.000, 21.875, 0.0),
                      p.of(61.402, 39.624, 0.0)
              ).linear(Math.toRadians(180), Math.toRadians(90)),
              line(p.of(61.402, 39.624, 0.0), p.of(61.402, 102.030, 0.0)).linear(
                      Math.toRadians(90),
                      Math.toRadians(90)
              ),
              curve(
                      p.of(61.402, 102.030, 0.0),
                      p.of(52.541, 127.213, 0.0),
                      p.of(30.000, 124.000, 0.0)
              ).linear(Math.toRadians(90), Math.toRadians(143.3))
      );

      TravelToPark = curve(
              p.of(30.000, 124.000, 0.0),
              p.of(35.621, 87.769, 0.0),
              p.of(12.896, 92.000, 0.0)
      ).linear(Math.toRadians(143.3), Math.toRadians(-90));
    }
  }

  public int autonomousPathUpdate() {
    switch (pathState) {
      case 0:
        follower.follow(paths.DriveToShoot);
        tracker.clearPathEvents();
        tracker.onParametric(
                0,
                0.000,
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
        follower.follow(paths.DriveToGarden);
        tracker.clearPathEvents();
        tracker.onParametric(
                0,
                0.490,
                NamedCommands.getCommand("captureElements")
        );
        tracker.setCurrentPath(paths.DriveToGarden);
        setPathState(5);
        break;
      case 5:
        if (!follower.isBusy()) {
          setPathState(6);
        }
        break;
      case 6:
        follower.follow(paths.line3);
        tracker.clearPathEvents();
        tracker.setCurrentPath(paths.line3);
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
        follower.follow(paths.line4);
        tracker.clearPathEvents();
        tracker.setCurrentPath(paths.line4);
        setPathState(11);
        break;
      case 11:
        if (!follower.isBusy()) {
          setPathState(12);
        }
        break;
      case 12:
        // Handled by previous chained path
        setPathState(13);
        break;
      case 13:
        // Handled by previous chained path
        setPathState(14);
        break;
      case 14:
        setPathState(15);
        break;
      case 15:
        if (pathTimer.seconds() < 0.05) { // Run once on entry
          NamedCommands.fireMulti(4); // <--- Pass any number of fires here!
        }
        if (pathTimer.milliseconds() > 4000) {
          setPathState(16);
        }
        break;
      case 16:
        follower.follow(paths.TravelToPark);
        tracker.clearPathEvents();
        tracker.setCurrentPath(paths.TravelToPark);
        setPathState(17);
        break;
      case 17:
        if (!follower.isBusy()) {
          setPathState(18);
        }
        break;
      case 18:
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

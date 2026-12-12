package com.turtletracerlib.pathing;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.OpModeStorage;

import java.util.ArrayList;
import java.util.List;

/**
 * Progress tracker for Turtle Tracer event markers along Pedro Pathing paths.
 */
public class ProgressTracker {
    private final Follower follower;
    private final Telemetry telemetry;
    private Path currentPath;

    private static class EventMarker {
        final double minT;
        final double maxT;
        final double timeMs;
        final Runnable command;
        boolean executed = false;

        EventMarker(double minT, double maxT, double timeMs, Runnable command) {
            this.minT = minT;
            this.maxT = maxT;
            this.timeMs = timeMs;
            this.command = command;
        }
    }

    private final List<EventMarker> events = new ArrayList<>();

    public ProgressTracker(Follower follower, Telemetry telemetry) {
        this.follower = follower;
        this.telemetry = telemetry;
    }

    public void clearPathEvents() {
        events.clear();
    }

    public void setCurrentPath(Path path) {
        this.currentPath = path;
    }

    public void onParametric(double minT, double maxT, Runnable command) {
        events.add(new EventMarker(minT, maxT, 0, command));
    }

    public void onTemporal(double timeMs, Runnable command) {
        events.add(new EventMarker(0, 1.0, timeMs, command));
    }

    public void onTemporal(double minT, double maxT, Runnable command) {
        events.add(new EventMarker(minT, maxT, 0, command));
    }

    public void update() {
        if (follower == null) return;
        NamedCommands.updateActions();

        // Save current pose to OpModeStorage for TeleOp handoff
        OpModeStorage.autonomousEndPose = follower.pose();

        // Automatically stream robot pose to Panels telemetry and field viewer
        try {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            double x = follower.pose().x();
            double y = follower.pose().y();
            double heading = follower.pose().heading();

            panels.addData("x", x);
            panels.addData("X", x);
            panels.addData("y", y);
            panels.addData("Y", y);
            panels.addData("heading", heading);
            panels.addData("Heading", heading);
            panels.update(telemetry);
        } catch (Exception ignored) {}

        for (EventMarker event : events) {
            if (!event.executed) {
                if (event.command != null) {
                    event.command.run();
                }
                event.executed = true;
            }
        }
    }
}

/*
* MIT License
*
* Copyright (c) 2026 Bear Metal
*
* Permission is hereby granted, free of charge, to any person obtaining a copy
* of this software and associated documentation files (the "Software"), to deal
* in the Software without restriction, including without limitation the rights
* to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
* copies of the Software, and to permit persons to whom the Software is
* furnished to do so, subject to the following conditions:
*
* The above copyright notice and this permission notice shall be included in all
* copies or substantial portions of the Software.
*
* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
* IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
* FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
* AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
* LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
* OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
* SOFTWARE.
*/
package org.tahomarobotics.robot.auto;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import java.util.ArrayList;
import java.util.List;
import org.tahomarobotics.robot.RobotContainer;
import org.tahomarobotics.robot.chassis.Chassis;
import org.tinylog.Logger;

/** Selects and runs PathPlanner paths for the XRP chassis. */
public final class Autonomous {
  private final Chassis chassis;

  private static final String NOTHING = "nothingburger";

  public final Selectable<String> firstPathChooser = new Selectable<>();
  public final Selectable<String> secondPathChooser = new Selectable<>();
  public final Selectable<String> thirdPathChooser = new Selectable<>();
  public final Selectable<Boolean> sideChooser = new Selectable<>();

  public Autonomous(RobotContainer container) {
    chassis = container.chassis;

    firstPathChooser.addDefault(NOTHING, NOTHING);
    firstPathChooser.add("1 Meter Forward", "1 Meter Forward");
    firstPathChooser.add("Matthew", "Matthew");
    firstPathChooser.add("Maya", "Maya");
    firstPathChooser.add("Rod", "Rod");
    firstPathChooser.add("Roxie", "Roxie");

    secondPathChooser.addDefault(NOTHING, NOTHING);

    thirdPathChooser.addDefault(NOTHING, NOTHING);

    sideChooser.addDefault("Depot Side", true);
    sideChooser.addDefault("Outpost Side", false);

    Tunables.publish("First Path Chooser", firstPathChooser);
    Tunables.publish("Second Path Chooser", secondPathChooser);
    Tunables.publish("Third Path Chooser", thirdPathChooser);
    Tunables.publish("Auto Side Chooser", sideChooser);
  }

  public Command refreshSelectedAuto() {
    return getAutonomousCommand();
  }

  public Command getAutonomousCommand() {
    String first = selectedOrDefault(firstPathChooser);
    boolean mirrorSide = Boolean.TRUE.equals(sideChooser.getSelected());
    return pathSequence(
        "Selected XRP Auto",
        mirrorSide,
        first,
        selectedOrDefault(secondPathChooser),
        selectedOrDefault(thirdPathChooser));
  }

  private String selectedOrDefault(Selectable<String> chooser) {
    String selected = chooser.getSelected();
    return selected == null ? NOTHING : selected;
  }

  private Command pathSequence(String autoName, boolean mirrorSide, String... pathNames) {
    List<PathPlannerPath> paths = new ArrayList<>();
    List<Command> commands = new ArrayList<>();
    List<Pose2d> pathPoses = new ArrayList<>();

    chassis.getElasticFieldVisualizer().getObject("autoTrajectory").setPoses(new Pose2d[0]);
    org.littletonrobotics.junction.Logger.recordOutput("Auto/SelectedPath", new Pose2d[0]);

    for (String pathName : pathNames) {
      if (pathName == null || pathName.isBlank() || NOTHING.equals(pathName)) {
        continue;
      }
      try {
        PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
        PathPlannerPath selectedPath = mirrorSide ? path.mirrorPath() : path;
        paths.add(selectedPath);
        pathPoses.addAll(selectedPath.getPathPoses());
      } catch (Exception exception) {
        Logger.error("Could not load PathPlanner path '{}': {}", pathName, exception.getMessage());
        DriverStationErrors.reportError(
            "Could not load PathPlanner path '" + pathName + "': " + exception.getMessage(), false);
        return Commands.none().withName("Missing Path: " + pathName);
      }
    }

    if (paths.isEmpty()) {
      return Commands.none().withName(autoName);
    }

    boolean flipForAlliance =
        MatchState.getAlliance().orElse(Alliance.BLUE)
            == Alliance.RED;
    Pose2d[] displayedPathPoses =
        pathPoses.stream()
            .map(pose -> flipForAlliance ? FlippingUtil.flipFieldPose(pose) : pose)
            .toArray(Pose2d[]::new);
    chassis.getElasticFieldVisualizer().getObject("autoTrajectory").setPoses(displayedPathPoses);
    org.littletonrobotics.junction.Logger.recordOutput("Auto/SelectedPath", displayedPathPoses);

    commands.add(chassis.resetOdometry(paths.get(0).getStartingDifferentialPose()));
    for (PathPlannerPath path : paths) {
      commands.add(chassis.followPath(path));
    }
    return Commands.sequence(commands.toArray(Command[]::new)).withName(autoName);
  }
}

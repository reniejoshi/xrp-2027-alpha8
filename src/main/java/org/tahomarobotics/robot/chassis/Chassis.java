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
package org.tahomarobotics.robot.chassis;

import static org.tahomarobotics.robot.chassis.ChassisConstants.CONTROLLER_DEADBAND;
import static org.tahomarobotics.robot.chassis.ChassisConstants.CONTROLLER_ROTATIONAL_SENSITIVITY;
import static org.tahomarobotics.robot.chassis.ChassisConstants.CONTROLLER_TRANSLATIONAL_SENSITIVITY;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.path.PathPlannerPath;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.command2.Command;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class Chassis {
  private final ChassisSubsystem chassis;

  public Chassis() {
    this(new ChassisSubsystem());
  }

  Chassis(ChassisSubsystem chassis) {
    this.chassis = chassis;

    try {
      RobotConfig robotConfig = RobotConfig.fromGUISettings();

      AutoBuilder.configure(
          chassis::getPose,
          chassis::resetOdometry,
          chassis::getRobotRelativeChassisVelocities,
          chassis::driveRobotRelativeChassisVelocities,
          new PPLTVController(0.02),
          robotConfig,
          () ->
              MatchState.getAlliance().orElse(Alliance.BLUE)
                  == Alliance.RED,
          chassis);
    } catch (Exception e) {
      e.printStackTrace();
      System.out.println("Pathplanner failed to load because of the error above ^");
    }
  }

  /** Creates a PathPlanner command that drives this chassis along the given path. */
  public Command followPath(PathPlannerPath path) {
    return AutoBuilder.followPath(path);
  }

  /** Creates a command that resets this chassis odometry to the given pose. */
  public Command resetOdometry(Pose2d pose) {
    return AutoBuilder.resetOdom(pose);
  }

  /** Returns the field visualizer published to NetworkTables for Elastic and AdvantageScope. */
  public Field2d getElasticFieldVisualizer() {
    return chassis.getElasticFieldVisualizer();
  }

  public void bindTeleopDrive(DoubleSupplier forward, DoubleSupplier rotate) {
    // This command won't be able to run any motors while disabled, but if it doesn't run while
    // disabled it doesn't get passed off correctly after autonomous.
    chassis.setDefaultCommand(
        chassis
            .run(
                () -> {
                  double forwardVal = -forward.getAsDouble();
                  double rotateVal = -rotate.getAsDouble();
                  double desensitizedForward =
                      desensitizePowerBased(forwardVal, CONTROLLER_TRANSLATIONAL_SENSITIVITY);
                  double desensitizedRotate =
                      desensitizePowerBased(rotateVal, CONTROLLER_ROTATIONAL_SENSITIVITY);
                  Logger.recordOutput("Chassis/TeleopForwardRaw", forwardVal);
                  Logger.recordOutput("Chassis/TeleopRotateRaw", rotateVal);
                  Logger.recordOutput("Chassis/TeleopForwardDesensitized", desensitizedForward);
                  Logger.recordOutput("Chassis/TeleopRotateDesensitized", desensitizedRotate);
                  chassis.arcadeDrive(desensitizedForward, desensitizedRotate, false);
                })
            .withName("Chassis::TeleopDrive")
            .ignoringDisable(false));
  }

  /**
   * Applies a controller deadband to an input value, then raises that value to the input power to
   * decrease it (a number less than 1 to a power greater than 1 will get smaller).
   *
   * @param value a double from -1.0 to 1.0, likely from a joystick axis
   * @param power the power that the value will be raised to. Values should be greater than 1.0,
   *     with larger values being more desensitized (likely won't be much greater than 2.0)
   * @return a double from -1.0 to 1.0 that will be less than value (or equal to it if value was at
   *     -1.0 or 1.0)
   */
  private double desensitizePowerBased(double value, double power) {
    value = MathUtil.applyDeadband(value, CONTROLLER_DEADBAND);
    value = Math.pow(Math.abs(value), power) * Math.signum(value);
    return value;
  }
}

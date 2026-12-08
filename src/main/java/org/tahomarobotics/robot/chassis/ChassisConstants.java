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

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.pathplanner.lib.config.PIDConstants;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

public class ChassisConstants {
  public static final double CONTROLLER_ROTATIONAL_SENSITIVITY = 2d;
  public static final double CONTROLLER_TRANSLATIONAL_SENSITIVITY = 1.3d;
  public static final double CONTROLLER_DEADBAND = 0.09d;

  public static final double NOMINAL_MOTOR_RPM = 90.0;

  public static final double GEAR_RATIO =
      (30.0 / 14.0) * (28.0 / 16.0) * (36.0 / 9.0) * (26.0 / 8.0); // 48.75:1
  public static final double COUNTS_PER_MOTOR_SHAFT_REV = 12.0;
  public static final double COUNTS_PER_REVOLUTION =
      COUNTS_PER_MOTOR_SHAFT_REV * GEAR_RATIO; // 585.0
  public static final double WHEEL_DIAMETER_INCH = 2.3622; // 60 mm
  public static final double TRACK_WIDTH_METERS = 0.155;

  public static final LinearVelocity MAX_LINEAR_VELOCITY =
      MetersPerSecond.of(
          (Math.PI * Units.inchesToMeters(WHEEL_DIAMETER_INCH)) * (NOMINAL_MOTOR_RPM / 60.0));

  public static final AngularVelocity MAX_ANGULAR_VELOCITY =
      RadiansPerSecond.of((2.0 * MAX_LINEAR_VELOCITY.in(MetersPerSecond)) / TRACK_WIDTH_METERS);

  public static final PIDConstants DRIVE_PID_CONSTANTS = new PIDConstants(1.0, 0.0, 0.0);
}

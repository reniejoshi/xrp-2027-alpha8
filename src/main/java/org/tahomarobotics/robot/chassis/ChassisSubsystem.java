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

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.DifferentialDriveKinematics;
import org.wpilib.math.kinematics.DifferentialDriveOdometry;
import org.wpilib.math.kinematics.DifferentialDriveWheelVelocities;
import org.wpilib.math.util.Units;
// import org.wpilib.BuiltInAccelerometer;
import org.wpilib.hardware.rotation.Encoder;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Tunables;
import org.wpilib.xrp.XRPGyro;
import org.wpilib.xrp.XRPMotor;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.AverageBuffer;

public class ChassisSubsystem extends AbstractSubsystem {
  private final XRPMotor leftDriveMotor, rightDriveMotor;
  private final Encoder leftEncoder, rightEncoder;
  private final XRPGyro gyro;
  // private final BuiltInAccelerometer accelerometer;
  private final DifferentialDrive differentialDrive;
  private final DifferentialDriveKinematics kinematics;
  private final DifferentialDriveOdometry odometry;
  private final Field2d elasticFieldVisualizer = new Field2d();
  private Pose2d pose;

  private final AverageBuffer leftSpeedBuffer = new AverageBuffer(5);
  private final AverageBuffer rightSpeedBuffer = new AverageBuffer(5);
  private double leftLastPosition;
  private double rightLastPosition;

  private boolean isPIDMode = false;
  private final PIDController leftPIDController =
      new PIDController(
          ChassisConstants.DRIVE_PID_CONSTANTS.kP,
          ChassisConstants.DRIVE_PID_CONSTANTS.kI,
          ChassisConstants.DRIVE_PID_CONSTANTS.kD);
  private final PIDController rightPIDController =
      new PIDController(
          ChassisConstants.DRIVE_PID_CONSTANTS.kP,
          ChassisConstants.DRIVE_PID_CONSTANTS.kI,
          ChassisConstants.DRIVE_PID_CONSTANTS.kD);

  ChassisSubsystem() {
    this.leftDriveMotor = new XRPMotor(RobotMap.LEFT_DRIVE_MOTOR_ID);
    this.rightDriveMotor = new XRPMotor(RobotMap.RIGHT_DRIVE_MOTOR_ID);
    rightDriveMotor.setInverted(true);
    this.differentialDrive = new DifferentialDrive(leftDriveMotor, rightDriveMotor);

    this.leftEncoder = new Encoder(4, 5);
    this.rightEncoder = new Encoder(6, 7);
    leftEncoder.setDistancePerPulse(
        (Math.PI * ChassisConstants.WHEEL_DIAMETER_INCH) / ChassisConstants.COUNTS_PER_REVOLUTION);
    rightEncoder.setDistancePerPulse(
        (Math.PI * ChassisConstants.WHEEL_DIAMETER_INCH) / ChassisConstants.COUNTS_PER_REVOLUTION);
    resetEncoders();

    leftLastPosition = Units.inchesToMeters(getLeftDistance());
    rightLastPosition = Units.inchesToMeters(getRightDistance());

    this.gyro = new XRPGyro();
    // this.accelerometer = new BuiltInAccelerometer();

    odometry =
        new DifferentialDriveOdometry(gyro.getRotation2d(), leftLastPosition, rightLastPosition);
    kinematics = new DifferentialDriveKinematics(ChassisConstants.TRACK_WIDTH_METERS);
    Tunables.publish("Field", elasticFieldVisualizer);
  }

  @Override
  public void subsystemPeriodic() {
    pose =
        odometry.update(
            gyro.getRotation2d(),
            Units.inchesToMeters(getLeftDistance()),
            Units.inchesToMeters(getRightDistance()));
    elasticFieldVisualizer.setRobotPose(pose);

    if (isPIDMode) {
      leftDriveMotor.setThrottle(leftPIDController.calculate(leftSpeedBuffer.getAverage()));
      rightDriveMotor.setThrottle(rightPIDController.calculate(rightSpeedBuffer.getAverage()));
    }

    Logger.recordOutput("Chassis/IsPIDMode", isPIDMode);
    Logger.recordOutput("Chassis/LeftEncoderCount", getLeftEncoderCount());
    Logger.recordOutput("Chassis/RightEncoderCount", getRightEncoderCount());
    Logger.recordOutput("Chassis/LeftDistance", getLeftDistance());
    Logger.recordOutput("Chassis/RightDistance", getRightDistance());
    Logger.recordOutput("Chassis/AverageDistance", getAverageDistance());
    Logger.recordOutput("Chassis/LeftMotorSpeed", leftDriveMotor.getThrottle());
    Logger.recordOutput("Chassis/RightMotorSpeed", rightDriveMotor.getThrottle());
    Logger.recordOutput("Chassis/Pose", pose);

    // Logger.recordOutput("Chassis/AccelerationX", getAccelerationX());
    // Logger.recordOutput("Chassis/AccelerationY", getAccelerationY());
    // Logger.recordOutput("Chassis/AccelerationZ", getAccelerationZ());
    Logger.recordOutput("Chassis/GyroAngleX", getGyroAngleX());
    Logger.recordOutput("Chassis/GyroAngleY", getGyroAngleY());
    Logger.recordOutput("Chassis/GyroAngleZ", getGyroAngleZ());
  }

  public void arcadeDrive(double forward, double rotation) {
    isPIDMode = false;
    differentialDrive.arcadeDrive(forward, rotation);
  }

  public void arcadeDrive(double forward, double rotation, boolean squareInputs) {
    isPIDMode = false;
    differentialDrive.arcadeDrive(forward, rotation, squareInputs);
  }

  public void driveRobotRelativeChassisVelocities(ChassisVelocities chassisSpeeds) {
    isPIDMode = true;
    DifferentialDriveWheelVelocities wheelSpeeds = kinematics.toWheelVelocities(chassisSpeeds);
    leftPIDController.setSetpoint(wheelSpeeds.left);
    rightPIDController.setSetpoint(wheelSpeeds.right);
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(
        gyro.getRotation2d(),
        Units.inchesToMeters(getLeftDistance()),
        Units.inchesToMeters(getRightDistance()),
        pose);
  }

  private void resetEncoders() {
    leftEncoder.reset();
    rightEncoder.reset();
  }

  private int getLeftEncoderCount() {
    return leftEncoder.get();
  }

  private int getRightEncoderCount() {
    return rightEncoder.get();
  }

  private double getLeftDistance() {
    return leftEncoder.getDistance();
  }

  private double getRightDistance() {
    return rightEncoder.getDistance();
  }

  private double getAverageDistance() {
    return (getLeftDistance() + getRightDistance()) / 2.0;
  }

  public Pose2d getPose() {
    return pose;
  }

  Field2d getElasticFieldVisualizer() {
    return elasticFieldVisualizer;
  }

  public ChassisVelocities getRobotRelativeChassisVelocities() {
    return kinematics.toChassisVelocities(
        new DifferentialDriveWheelVelocities(
            leftSpeedBuffer.getAverage(), rightSpeedBuffer.getAverage()));
  }

  // private double getAccelerationX() {
  //   return accelerometer.getX();
  // }

  // private double getAccelerationY() {
  //   return accelerometer.getY();
  // }

  // private double getAccelerationZ() {
  //   return accelerometer.getZ();
  // }

  private double getGyroAngleX() {
    return gyro.getAngleX();
  }

  private double getGyroAngleY() {
    return gyro.getAngleY();
  }

  private double getGyroAngleZ() {
    return gyro.getAngleZ();
  }

  public void resetGyro() {
    gyro.reset();
  }
}

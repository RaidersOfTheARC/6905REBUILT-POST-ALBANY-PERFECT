// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.Optional;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
public class Robot extends TimedRobot

{
  

  private static Robot   instance;
  private Command m_autonomousCommand;

  private RobotContainer m_robotContainer;

  private Timer disabledTimer;
  

  public Robot()
  {
    
    instance = this;
    CameraServer.startAutomaticCapture();
  }

  public static Robot getInstance()
  {
    return instance;
  }
public boolean isHubActive() {
    Optional<Alliance> alliance = DriverStation.getAlliance();
    if (alliance.isEmpty()) return false;

    if (DriverStation.isAutonomousEnabled()) return true;
    if (!DriverStation.isTeleopEnabled()) return false;

    double matchTime = DriverStation.getMatchTime();
    if (matchTime < 0) return true; // safety

    String gameData = DriverStation.getGameSpecificMessage();
    if (gameData.isEmpty()) return true;

    boolean redInactiveFirst = gameData.length() > 0 && gameData.charAt(0) == 'R';

    boolean shift1Active = switch (alliance.get()) {
        case Red -> !redInactiveFirst;
        case Blue -> redInactiveFirst;
    };

    if (matchTime > 130) return true;
    if (matchTime > 105) return shift1Active;
    if (matchTime > 80)  return !shift1Active;
    if (matchTime > 55)  return shift1Active;
    if (matchTime > 30)  return !shift1Active;
    return true;
}
  @Override
  public void robotInit()
  {
     m_robotContainer = new RobotContainer();
  disabledTimer = new Timer();

  // Send camera stream to SmartDashboard
  var camera = CameraServer.startAutomaticCapture(0);
  camera.setResolution(320, 240);  // lower res = less lag on field
  camera.setFPS(15);               // keep bandwidth reasonable

  if (isSimulation())
  {
    DriverStation.silenceJoystickConnectionWarning(true);
  }
    if (isSimulation())
    {
      DriverStation.silenceJoystickConnectionWarning(true);
    }
    edu.wpi.first.cscore.MjpegServer mjpegServer = 
      (edu.wpi.first.cscore.MjpegServer) CameraServer.getServer();
  mjpegServer.setCompression(25);  // heavy compression
  mjpegServer.setDefaultCompression(25);
  mjpegServer.setFPS(15);  
  }

@Override
public void autonomousInit()
{
  m_autonomousCommand = m_robotContainer.getAutonomousCommand();
  if (m_autonomousCommand != null)
  {
    m_autonomousCommand.schedule();
  }
}
  @Override
  public void robotPeriodic()
  {
    SmartDashboard.putBoolean("Hub Active", isHubActive());
   SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());
    CommandScheduler.getInstance().run();

    // Updates battery voltage on Elastic every loop
    SmartDashboard.putNumber("Battery Voltage", RobotController.getBatteryVoltage());
  }}

  // ... rest of your file stays exactly the same
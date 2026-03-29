package frc.robot.subsystems;

import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.Solenoid;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class HopperSubsystem extends SubsystemBase
{
  private final Solenoid hopperSolenoid =
      new Solenoid(
          Constants.HopperConstants.PNEUMATICS_MODULE_ID,
          PneumaticsModuleType.REVPH,
          Constants.HopperConstants.HOPPER_SOLENOID_CHANNEL);

  private final Timer oscillateTimer = new Timer();

  private boolean oscillating = false;
  private boolean extended = false;

  public HopperSubsystem()
  {
    retract();
  }

  public void extend()
  {
    hopperSolenoid.set(true);
    extended = true;
  }

  public void retract()
  {
    hopperSolenoid.set(false);
    extended = false;
  }

  public void toggle()
  {
    if (extended)
    {
      retract();
    }
    else
    {
      extend();
    }
  }

  public boolean isExtended()
  {
    return extended;
  }

  public void startOscillating()
  {
    oscillating = true;
    oscillateTimer.reset();
    oscillateTimer.start();
  }

  public void stopOscillating()
  {
    oscillating = false;
    oscillateTimer.stop();
    oscillateTimer.reset();
    retract();
  }

  public boolean isOscillating()
  {
    return oscillating;
  }

  @Override
  public void periodic()
  {
    if (oscillating
        && oscillateTimer.hasElapsed(Constants.HopperConstants.OSCILLATE_PERIOD_SECONDS))
    {
      toggle();
      oscillateTimer.reset();
      oscillateTimer.start();
    }
  }
}
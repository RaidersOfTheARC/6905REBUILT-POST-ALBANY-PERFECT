package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class IntakeSubsystem extends SubsystemBase
{
  private final SparkMax pivotMotor =
      new SparkMax(Constants.IntakeConstants.PIVOT_MOTOR_ID, MotorType.kBrushless);

  private final SparkMax rollerMotor =
      new SparkMax(Constants.IntakeConstants.ROLLER_MOTOR_ID, MotorType.kBrushless);

  private final Timer deployTimer = new Timer();

  private boolean deploying = false;
  private boolean deployed = false;

  public IntakeSubsystem()
  {
    configurePivotMotor();
    configureRollerMotor();
  }

  private void configurePivotMotor()
  {
    SparkMaxConfig config = new SparkMaxConfig();

    config.idleMode(IdleMode.kBrake).inverted(Constants.IntakeConstants.PIVOT_INVERTED)
          .smartCurrentLimit(Constants.IntakeConstants.PIVOT_CURRENT_LIMIT);

    pivotMotor.configure(
        config,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  private void configureRollerMotor()
  {
    SparkMaxConfig config = new SparkMaxConfig();

    config.idleMode(IdleMode.kCoast).inverted(Constants.IntakeConstants.ROLLER_INVERTED)
          .smartCurrentLimit(Constants.IntakeConstants.ROLLER_CURRENT_LIMIT);

    rollerMotor.configure(
        config,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  public void startDeploy()
  {
    if (!deployed)
    {
      deployTimer.reset();
      deployTimer.start();
      deploying = true;
    }
  }

  public void runRoller()
  {
    rollerMotor.set(Constants.IntakeConstants.INTAKE_SPEED);
  }

  public void stopRoller()
  {
    rollerMotor.stopMotor();
  }

  public void movePivotUp()
  {
    pivotMotor.set(Constants.IntakeConstants.PIVOT_UP_SPEED);
    deploying = false;
  }

  public void movePivotDown()
  {
    pivotMotor.set(Constants.IntakeConstants.PIVOT_DOWN_SPEED);
  }

  public void stopPivot()
  {
    pivotMotor.stopMotor();
  }

  public boolean isDeployed()
  {
    return deployed;
  }

  @Override
  public void periodic()
  {
    if (deploying)
    {
      if (deployTimer.get() < Constants.IntakeConstants.DEPLOY_TIME_SECONDS)
      {
        movePivotDown();
      }
      else
      {
        stopPivot();
        deployTimer.stop();
        deploying = false;
        deployed = true;
      }
    }
  }
}
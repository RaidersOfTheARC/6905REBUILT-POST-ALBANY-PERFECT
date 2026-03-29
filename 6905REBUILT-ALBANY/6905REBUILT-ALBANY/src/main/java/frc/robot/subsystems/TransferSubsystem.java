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

public class TransferSubsystem extends SubsystemBase {
    private final SparkMax transferMotor =
      new SparkMax(Constants.TransferConstants.TRANSFER_MOTOR_ID, MotorType.kBrushless);

  private final Timer deployTimer = new Timer();

  private boolean deploying = false;
  private boolean deployed = false;
    public TransferSubsystem()
  {
    configureMotor();
  }

  private void configureMotor()
  {
    SparkMaxConfig config = new SparkMaxConfig();

    config.idleMode(IdleMode.kBrake)
          .inverted(Constants.TransferConstants.INVERTED)
          .smartCurrentLimit(Constants.TransferConstants.CURRENT_LIMIT);

    transferMotor.configure(
        config,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  // Run transfer (clockwise only)
  public void runTransfer()
  {
    transferMotor.set(Constants.TransferConstants.TRANSFER_SPEED);
  }

  // Optional slower mode
  public void runSlow()
  {
    transferMotor.set(Constants.TransferConstants.SLOW_SPEED);
  }

  // Stop motor
  public void stopTransfer()
  {
    transferMotor.stopMotor();
  }
}
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class OuttakeSubsystem extends SubsystemBase
{
  private final TalonFX krakenMotor =
      new TalonFX(Constants.OuttakeConstants.KRAKEN_MOTOR_ID);

  private final SparkMax neoMotor =
      new SparkMax(Constants.OuttakeConstants.NEO_MOTOR_ID, MotorType.kBrushless);

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0);

  public OuttakeSubsystem()
  {
    configureKraken();
    configureNeo();
  }

  private void configureKraken()
  {
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.CurrentLimits = new CurrentLimitsConfigs()
        .withSupplyCurrentLimit(Constants.OuttakeConstants.KRAKEN_CURRENT_LIMIT)
        .withSupplyCurrentLimitEnable(true);

    config.MotorOutput = new MotorOutputConfigs()
        .withNeutralMode(NeutralModeValue.Coast)
        .withInverted(
            Constants.OuttakeConstants.KRAKEN_INVERTED
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive);

    config.Slot0 = new Slot0Configs()
        .withKV(Constants.OuttakeConstants.kV);

    krakenMotor.getConfigurator().apply(config);
  }

  private void configureNeo()
  {
    SparkMaxConfig config = new SparkMaxConfig();

    config
        .idleMode(IdleMode.kCoast)
        .inverted(Constants.OuttakeConstants.NEO_INVERTED)
        .smartCurrentLimit(Constants.OuttakeConstants.NEO_CURRENT_LIMIT);

    neoMotor.configure(
        config,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  public void RunShooterHigh()
  {
    double rps = Constants.OuttakeConstants.SHOOTER_RPM / 60.0;
    krakenMotor.setControl(velocityRequest.withVelocity(rps));
    neoMotor.set(Constants.OuttakeConstants.NEO_SPEED);
  }

  public void stop()
  {
    krakenMotor.stopMotor();
    neoMotor.stopMotor();
  }

  public Command runShooterCommand()
  {
    return runOnce(this::RunShooterHigh);
  }

  public Command stopCommand()
  {
    return runOnce(this::stop);
  }
}
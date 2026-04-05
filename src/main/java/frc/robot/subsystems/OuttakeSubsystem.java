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
  //private final TalonFX krakenMotor =
      //new TalonFX(Constants.OuttakeConstants.KRAKEN_MOTOR_ID);

  private final SparkMax lowerNeoMotor =
      new SparkMax(Constants.OuttakeConstants.NEO_MOTOR_ID, MotorType.kBrushless);

  private final SparkMax upperNeoMotor =
      new SparkMax(Constants.OuttakeConstants.NEO_MOTOR_ID2, MotorType.kBrushless);

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0);

  public OuttakeSubsystem()
  {
    configureNeo1();
    configureNeo2();
  }

  /*private void configureKraken()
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

    // Minimal feedforward
    config.Slot0 = new Slot0Configs()
        .withKV(Constants.OuttakeConstants.kV);

    krakenMotor.getConfigurator().apply(config);
  }*/

  private void configureNeo1()
  {
    SparkMaxConfig config = new SparkMaxConfig();

    config
        .idleMode(IdleMode.kCoast)
        .inverted(Constants.OuttakeConstants.NEO_INVERTED)
        .smartCurrentLimit(Constants.OuttakeConstants.NEO_CURRENT_LIMIT);

    lowerNeoMotor.configure(
        config,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  private void configureNeo2()
  {
    SparkMaxConfig config = new SparkMaxConfig();

    config
        .idleMode(IdleMode.kCoast)
        .inverted(Constants.OuttakeConstants.NEO_INVERTED2)
        .smartCurrentLimit(Constants.OuttakeConstants.NEO_CURRENT_LIMIT);

    upperNeoMotor.configure(
        config,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  public void setShooter(double neoSpeed2, double neoSpeed)
  {
    // Kraken RPM (converted to RPS)
   // double rps = rpm / 60.0;
    //krakenMotor.setControl(velocityRequest.withVelocity(rps));

    // NEO simple percent output
    lowerNeoMotor.set(neoSpeed);
    upperNeoMotor.set(neoSpeed2);
  }

  public void high()
  {
    setShooter(
        Constants.OuttakeConstants.LOWER_NEO_SPEED,
        Constants.OuttakeConstants.UPPER_NEO_SPEED);
  }

  public void stop()
  {
    lowerNeoMotor.stopMotor();
    upperNeoMotor.stopMotor();
  }

  public Command highCommand()
  {
    return runOnce(this::high);
  }

  public Command stopCommand()
  
  {
    return runOnce(this::stop);
  }
}
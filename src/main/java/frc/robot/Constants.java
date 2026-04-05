package frc.robot;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import swervelib.math.Matter;

public final class Constants
{
  public static final double ROBOT_MASS = (148 - 20.3) * 0.453592;
  public static final Matter CHASSIS =
      new Matter(new Translation3d(0, 0, Units.inchesToMeters(8)), ROBOT_MASS);
  public static final double LOOP_TIME = 0.02;
  public static final double MAX_SPEED = Units.feetToMeters(14.5);
  public static final class DrivebaseConstants
  {
    public static final double WHEEL_LOCK_TIME = 10;
  }
  public static class OperatorConstants
  {
    public static final double DEADBAND         = 0.1;
    public static final double LEFT_Y_DEADBAND  = 0.1;
    public static final double RIGHT_X_DEADBAND = 0.1;

    public static final double TURN_CONSTANT    = 6;
  }
  public static final class TransferConstants{
   public static final int TRANSFER_MOTOR_ID = 10;
  public static final boolean INVERTED = false;
  public static final int CURRENT_LIMIT = 40;
  public static final double TRANSFER_SPEED = 0.05;
  public static final double SLOW_SPEED = 0.05;
  }
  public static final class IntakeConstants
  {
    public static final int PIVOT_MOTOR_ID = 12;
    public static final int ROLLER_MOTOR_ID = 9;

    public static final boolean PIVOT_INVERTED = false;
    public static final boolean ROLLER_INVERTED = false;

    public static final int PIVOT_CURRENT_LIMIT = 50;
    public static final int ROLLER_CURRENT_LIMIT = 40;

    public static final double PIVOT_DOWN_SPEED = 0.35;
    public static final double PIVOT_UP_SPEED = -0.65;

    public static final double DEPLOY_TIME_SECONDS = 0.5;

    public static final double INTAKE_SPEED = -0.8;
  }
  public static final class OuttakeConstants
  {
    //public static final int KRAKEN_MOTOR_ID = 13;
    public static final int NEO_MOTOR_ID = 11;
    public static final int NEO_MOTOR_ID2 = 16;

    //public static final boolean KRAKEN_INVERTED = false;
    public static final boolean NEO_INVERTED = true;
    public static final boolean NEO_INVERTED2 = true;

    //public static final int KRAKEN_CURRENT_LIMIT = 60;
    public static final int NEO_CURRENT_LIMIT = 40;

    // Kraken RPM targets
    public static final double LOW_RPM = 2000.0;
    public static final double MEDIUM_RPM = 3500.0;
    public static final double HIGH_RPM = 6000.0;

    // NEO open-loop speeds
    public static final double LOWER_NEO_SPEED = 0.3;
    public static final double UPPER_NEO_SPEED = 1.0;

    // Basic feedforward for Kraken
    public static final double kV = 0.12;
  }
  public static final class HopperConstants
  {
    public static final int PNEUMATICS_MODULE_ID = 15;
    public static final int HOPPER_SOLENOID_CHANNEL = 0;

    // Time between switching states while feeding
    public static final double OSCILLATE_PERIOD_SECONDS = 0.25;
  }
}
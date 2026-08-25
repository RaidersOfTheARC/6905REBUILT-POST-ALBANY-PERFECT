package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.HopperSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.OuttakeSubsystem;
import frc.robot.subsystems.TransferSubsystem;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

import java.io.File;

import swervelib.SwerveInputStream;

public class RobotContainer
{
  private final SendableChooser<Command> autoChooser;

  final CommandXboxController driverXbox = new CommandXboxController(0);
  final CommandXboxController driverXbox2 = new CommandXboxController(1);
  final Joystick flight = new Joystick(2);

  private final SwerveSubsystem drivebase =
      new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/neo"));

  private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  private final OuttakeSubsystem outtakeSubsystem = new OuttakeSubsystem();
  private final HopperSubsystem hopperSubsystem = new HopperSubsystem();
  private final TransferSubsystem transferSubsystem = new TransferSubsystem();

  SwerveInputStream driveAngularVelocity =
      SwerveInputStream.of(
              drivebase.getSwerveDrive(),
              () -> driverXbox.getLeftY() * 0.9,
              () -> driverXbox.getLeftX() * 0.9)
          .withControllerRotationAxis(() -> {
            double stickX = driverXbox.getRightX() * -1;

            if (Math.abs(driverXbox.getRightX()) > 0.05)
            {
              return stickX;
            }

            double clockwise = driverXbox.getRightTriggerAxis();
            double counterclockwise = driverXbox.getLeftTriggerAxis();

            double slowRotateSpeed = 0.3;
            return (clockwise - counterclockwise) * slowRotateSpeed;
          })
          .deadband(OperatorConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);

  SwerveInputStream driveDirectAngle =
      driveAngularVelocity.copy()
          .withControllerHeadingAxis(flight::getX, flight::getY)
          .headingWhile(true);

  SwerveInputStream driveRobotOriented =
      driveAngularVelocity.copy()
          .robotRelative(true)
          .allianceRelativeControl(false);

  public RobotContainer()
  {
    configureBindings();

    DriverStation.silenceJoystickConnectionWarning(true);

    NamedCommands.registerCommand("RunShooterHigh",
      Commands.parallel(
          Commands.runOnce(outtakeSubsystem::RunShooterHigh, outtakeSubsystem),
          Commands.runOnce(transferSubsystem::runTransfer, transferSubsystem)
      ));

    NamedCommands.registerCommand("StopShooter",
        Commands.runOnce(outtakeSubsystem::stop, outtakeSubsystem));
    
    NamedCommands.registerCommand("StopTransfer", 
        Commands.runOnce(transferSubsystem::stopTransfer, transferSubsystem));

    //NamedCommands.registerCommand("ExtendHopper",
        //Commands.runOnce(hopperSubsystem::extend, hopperSubsystem));

    NamedCommands.registerCommand("DropIntake",
        Commands.runOnce(intakeSubsystem::movePivotDown, intakeSubsystem));

    NamedCommands.registerCommand("PickupIntake",
        Commands.runOnce(intakeSubsystem::movePivotUp, intakeSubsystem));

    NamedCommands.registerCommand("RunIntake",
        Commands.runOnce(intakeSubsystem::runRoller, intakeSubsystem));

    NamedCommands.registerCommand("StopIntake",
        Commands.runOnce(intakeSubsystem::stopRoller, intakeSubsystem));
      
    NamedCommands.registerCommand("StopAll",
      Commands.parallel(
          Commands.runOnce(intakeSubsystem::stopRoller, intakeSubsystem),
          Commands.runOnce(transferSubsystem::stopTransfer, transferSubsystem),
          Commands.runOnce(outtakeSubsystem::stop, outtakeSubsystem)
      ));
        ;
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void configureBindings()
  {
    Command driveFieldOrientedAngularVelocity = drivebase.driveFieldOriented(driveAngularVelocity);
    drivebase.setDefaultCommand(driveFieldOrientedAngularVelocity);

    // Basic drivetrain buttons
    driverXbox.a().onTrue(Commands.runOnce(drivebase::zeroGyroWithAlliance, drivebase));
    driverXbox.x().onTrue(Commands.runOnce(drivebase::lock, drivebase));
    driverXbox.b().onTrue(drivebase.centerModulesCommand());

    // Shooter control
    driverXbox2.povUp()
        .whileTrue(new RunCommand(outtakeSubsystem::RunShooterHigh, outtakeSubsystem));
    driverXbox2.povUp()
        .onFalse(new RunCommand(outtakeSubsystem::stop, outtakeSubsystem));
    
    driverXbox2.povUp()
        .whileTrue(new RunCommand(transferSubsystem::runTransfer, transferSubsystem));

    driverXbox2.povUp()
        .onFalse(new RunCommand(transferSubsystem::stopTransfer, transferSubsystem));

    //driverXbox2.povDown()
        //.onTrue(new InstantCommand(outtakeSubsystem::stop, outtakeSubsystem));

    //driverXbox2.povDown()
        //.onTrue(new InstantCommand(transferSubsystem::stopTransfer, transferSubsystem));

    // Optional manual intake roller
    driverXbox2.a()
        .whileTrue(new RunCommand(intakeSubsystem::runRoller, intakeSubsystem))
        .onFalse(new InstantCommand(intakeSubsystem::stopRoller, intakeSubsystem));

    driverXbox2.leftBumper()
        .whileTrue(new RunCommand(intakeSubsystem::movePivotUp, intakeSubsystem))
        .onFalse(new InstantCommand(intakeSubsystem::stopPivot, intakeSubsystem));

    driverXbox2.rightBumper()
        .whileTrue(new RunCommand(intakeSubsystem::movePivotDown, intakeSubsystem))
        .onFalse(new InstantCommand(intakeSubsystem::stopPivot, intakeSubsystem));

    driverXbox2.x().onTrue(Commands.runOnce(hopperSubsystem::extend, hopperSubsystem));
    driverXbox2.b().onTrue(Commands.runOnce(hopperSubsystem::retract, hopperSubsystem));
  }

  public Command getAutonomousCommand()
  {
    Command selected = autoChooser.getSelected();
    return selected != null ? selected : Commands.none();
  }

  public void setMotorBrake(boolean brake)
  {
    drivebase.setMotorBrake(brake);
  }

  public void startAutoIntake()
  {
    intakeSubsystem.startDeploy();
    intakeSubsystem.runRoller();
  }

  public void startTeleopIntake()
  {
    intakeSubsystem.runRoller();
  }

  public void extendHopper()
  {
    // hopperSubsystem.extend();
  }

  public Command getAutoStartupCommand()
  {
    return Commands.sequence(
        Commands.runOnce(this::startAutoIntake),
        Commands.waitSeconds(3.0),
        Commands.runOnce(this::extendHopper));
  }
}
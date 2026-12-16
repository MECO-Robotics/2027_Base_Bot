package frc.robot.commands.drive;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.constants.drive.DrivetrainConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.util.mechanical_advantage.LoggedTunableNumber;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Factory methods for drivetrain teleop and characterization commands. */
public class DriveCommands {
  private static final LoggedTunableNumber DEADBAND =
      new LoggedTunableNumber("DriveCommands/Deadband", 0.05);
  private static final LoggedTunableNumber ANGLE_KP =
      new LoggedTunableNumber("DriveCommands/Angle_KP", 15.0);
  private static final LoggedTunableNumber ANGLE_KD =
      new LoggedTunableNumber("DriveCommands/Angle_KD", 0.01);
  private static final LoggedTunableNumber ANGLE_MAX_VELOCITY =
      new LoggedTunableNumber("DriveCommands/Angle_Max_Velocity", 25.0);
  // private static final LoggedTunableNumber FF_START_DELAY = new
  // LoggedTunableNumber("DriveCommands/FF_Start_Delay",
  // 2.0); // Secs
  // private static final LoggedTunableNumber FF_RAMP_RATE = new
  // LoggedTunableNumber("DriveCommands/FF_Ramp_Rate", 0.1); // Volts/Sec
  // private static final LoggedTunableNumber WHEEL_RADIUS_MAX_VELOCITY = new
  // LoggedTunableNumber(
  // "DriveCommands/Wheel_Radius_Max_Velocity", 0.25); // Rad/Sec
  // private static final LoggedTunableNumber WHEEL_RADIUS_RAMP_RATE = new
  // LoggedTunableNumber(
  // "DriveCommands/Wheel_Radius_Ramp_Rate", 0.05); // Rad/Sec^2

  private DriveCommands() {}

  /** Maps joystick x/y inputs into a deadbanded, squared translation command. */
  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    // Apply deadband
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND.get());
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

    // Square magnitude for more precise control
    linearMagnitude = linearMagnitude * linearMagnitude;

    // Return new linear velocity
    return new Pose2d(new Translation2d(), linearDirection)
        .transformBy(new Transform2d(linearMagnitude, 0.0, new Rotation2d()))
        .getTranslation();
  }

  /**
   * Field relative drive command using joystick for linear control and PID for angular control.
   * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
   * absolute rotation with a joystick.
   */
  public static Command joystickDriveAtAngle(
      CommandSwerveDrivetrain drivetrain,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier,
      double maxSpeed) {

    SwerveRequest.FieldCentricFacingAngle driveAtAngleRequest =
        new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(maxSpeed * DEADBAND.get())
            .withRotationalDeadband(DrivetrainConstants.MAX_ANGULAR_RATE * DEADBAND.get())
            .withDriveRequestType(DriveRequestType.Velocity);
    driveAtAngleRequest.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return Commands.run(
            () -> {
              driveAtAngleRequest.HeadingController.setPID(ANGLE_KP.get(), 0.0, ANGLE_KD.get());
              // Get linear velocity
              Translation2d linearVelocity =
                  getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble())
                      .times(maxSpeed);
              double maxAngularRate =
                  Math.min(ANGLE_MAX_VELOCITY.get(), DrivetrainConstants.MAX_ANGULAR_RATE);
              Rotation2d operatorRelativeTarget =
                  toOperatorPerspectiveTarget(
                      rotationSupplier.get(), MatchState.getAlliance().orElse(Alliance.BLUE));

              drivetrain.setControl(
                  driveAtAngleRequest
                      .withVelocityX(linearVelocity.getX())
                      .withVelocityY(linearVelocity.getY())
                      .withTargetDirection(operatorRelativeTarget)
                      .withMaxAbsRotationalRate(maxAngularRate));
            },
            drivetrain)

        // Reset PID controller when command starts
        .beforeStarting(() -> driveAtAngleRequest.HeadingController.reset());
  }

  /**
   * Converts an absolute field heading into the operator-relative heading expected by CTRE's
   * facing-angle request. CTRE adds the configured Red operator perspective inside the request, so
   * pre-subtract it to avoid applying the alliance rotation twice while preserving driver-relative
   * translation.
   */
  static Rotation2d toOperatorPerspectiveTarget(Rotation2d fieldTarget, Alliance alliance) {
    return alliance == Alliance.RED ? fieldTarget.minus(Rotation2d.PI) : fieldTarget;
  }

  // // public static Command azimuthTuning()

  public static Command resetHeading(CommandSwerveDrivetrain drive) {
    return Commands.runOnce(() -> drive.seedFieldCentric(Rotation2d.fromDegrees(0)));
  }
}

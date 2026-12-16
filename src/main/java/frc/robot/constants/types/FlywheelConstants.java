package frc.robot.constants.types;

import org.wpilib.hardware.bus.CANPort;

/** Shared constants and configuration records for flywheel/roller mechanisms. */
public class FlywheelConstants {
  /** Closed-loop and feedforward gains for one flywheel mechanism. */
  public record FlywheelGains(
      double kP,
      double kI,
      double kD,
      double kS,
      double kV,
      double kA,
      double kMaxAccel,
      double kTolerance) {}

  /**
   * Hardware mapping and mechanical constants for one flywheel instance.
   *
   * @param canIds CAN IDs of the motors in the flywheel mechanism, in order from closest to
   *     furthest from the shooter. NOTE: if multple CAN IDs are added, they should be in the same CAN Bus 
   *     for the port perameter.
   * @param reversed Whether each motor is reversed. First boolean corresponds to clockwise
   *     positive, / rest of the booleans correspond to whether each subsequent motor is reversed
   *     relative to the first motor.
   * @param gearRatio The gear ratio between the motor and the flywheel (output speed / motor
   *     speed).
   * @param momentOfInertiaKgMetersSquared Flywheel mechanism moment of inertia in kg*m^2 for sim
   *     modeling.
   * @param currentLimit The current limit for the motors in amps.
   * @param port the port used for the CAN bus that the Flywheel is in. 
   *     NOTE: Only use CAN_S0-4, as the rest is used for Motioncore (S0 for CAN port 0, S1 for port 1, and so on).
   * @param canBus If on CANivore/other, the canbus name the CAN bus is in, otheriwse use port.
   * @param isCanivore true if the CAN bus used is on a CANivore, otherwise false
   */
  public record FlywheelHardwareConfig(
      int[] canIds,
      boolean[] reversed,
      double gearRatio,
      double momentOfInertiaKgMetersSquared,
      int currentLimit,
      CANPort port,
      String canBus,
      boolean isCanivore) {}

  /** Reference hardware config used as a template when adding new flywheels. */
  public static final FlywheelHardwareConfig EXAMPLE_CONFIG =
      new FlywheelHardwareConfig(new int[] {1}, new boolean[] {true}, 2.0, 0.025, 40, CANPort.CAN_S0, "", false);

  /** Reference gains used as a template when adding new flywheels. */
  public static final FlywheelGains EXAMPLE_GAINS =
      new FlywheelGains(0.2, 0.0, 0.0, 0.35, 0.065, 0.0, 1.0, 1.0);
}

package frc.robot.util;

import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.StatusCode;
import org.wpilib.system.Timer;
import java.util.function.Supplier;

public class PhoenixUtil {
  /** Attempts to run the command until no error is produced. */
  public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    for (int i = 0; i < maxAttempts; i++) {
      var error = command.get();
      if (error.isOK()) break;
    }
  }

  // public static double[] getSimulationOdometryTimeStamps() {
  //   final double[] odometryTimeStamps = new double[SimulatedArena.getSimulationSubTicksIn1Period()];
  //   for (int i = 0; i < odometryTimeStamps.length; i++) {
  //     odometryTimeStamps[i] =
  //         Timer.getTimestamp() - 0.02 + i * SimulatedArena.getSimulationDt().in(Seconds);
  //   }

  //   return odometryTimeStamps;
  // }
}

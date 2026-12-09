package frc.robot.elevator;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import static edu.wpi.first.units.Units.Volts;
import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;

public interface ElevatorIO {

    @AutoLog
    public class ElevatorInputs {
        public boolean connected = false;
        public LinearVelocity velocity = MetersPerSecond.zero();
        public LinearAcceleration accel = MetersPerSecondPerSecond.zero();
        public double currentPosition = 0.0;
        public double targetPosition = 0.0;
        public Voltage voltage = Volts.zero();
        public Current stator = Amps.zero();
        public Current supply = Amps.zero();
        public Temperature temp = Celsius.zero();
    }

    public default void updateInputs(ElevatorInputs inputs) {}

    public default void setVoltage(double volts) {}

    public default void setTargetPosition(double setpoint) {}

}

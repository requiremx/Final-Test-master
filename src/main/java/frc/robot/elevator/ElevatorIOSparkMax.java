package frc.robot.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.StatusSignal;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkParameters;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.RobotMap;

public class ElevatorIOSparkMax implements ElevatorIO {

    private SparkMax motor;
    private SparkMaxConfig config;
    private ProfiledPIDController controller = new ProfiledPIDController(ElevatorConstants.kP, ElevatorConstants.kI, ElevatorConstants.kD, new Constraints(1.0, 1.0));

    private StatusSignal<Temperature> temperature;
    private StatusSignal<LinearVelocity> velocity;
    private StatusSignal<LinearAcceleration> accel;
    private StatusSignal<Voltage> voltage;
    private StatusSignal<Current> stator;
    private StatusSignal<Current> supply;

    private double targetPosition;

    public ElevatorIOSparkMax() {
        StatusSignal.setUpdateFrequencyForAll(50.0, temperature, velocity, accel, voltage, stator, supply);

        motor = new SparkMax(RobotMap.Elevator.ELEVATOR_DEVICE_ID, MotorType.kBrushless);
        config = new SparkMaxConfig();
        motor.configure(config, 
        ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

        @Override
    public void updateInputs(ElevatorInputs inputs) {
        StatusSignal.refreshAll(temperature, velocity, accel, voltage, stator, supply);

        inputs.connected = StatusSignal.isAllGood(temperature, velocity, accel, voltage, stator, supply);
        inputs.targetPosition = targetPosition;
        inputs.velocity = MetersPerSecond.of(0);
        inputs.accel = MetersPerSecondPerSecond.of(0);
        inputs.voltage = Volts.of(motor.getBusVoltage());
        inputs.stator = Amps.zero();
        inputs.supply = Amps.zero();
        inputs.temp = Celsius.zero();
    }

    @Override
    public void setVoltage(double volts) {
        motor.setVoltage(volts);
    }

    public void stopMotor() {
        motor.setVoltage(0.0);
    }

    @Override
    public void setTargetPosition(double setpoint) {
        targetPosition = setpoint;
    }
}

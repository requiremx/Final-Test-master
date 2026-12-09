package frc.robot.elevator;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.RobotMap;

public class ElevatorIOTalonFX implements ElevatorIO {
    TalonFX talon;
    TalonFXConfiguration config;
    ProfiledPIDController pid = new ProfiledPIDController(ElevatorConstants.kP, ElevatorConstants.kI, ElevatorConstants.kD, new Constraints(1.0, 1.0));
    VoltageOut request;

    private double targetPosition;
    private double currentPosition;

    private StatusSignal<LinearVelocity> velocity;
    private StatusSignal<LinearAcceleration> accel;
    private StatusSignal<Voltage> voltage;
    private StatusSignal<Current> stator;
    private StatusSignal<Current> supply;

    public ElevatorIOTalonFX() {
        talon = new TalonFX(RobotMap.Elevator.ELEVATOR_DEVICE_ID);
        config = new TalonFXConfiguration();
        talon.getConfigurator().apply(config);

        voltage = talon.getMotorVoltage();
        stator = talon.getStatorCurrent();
        supply = talon.getSupplyCurrent();

        StatusSignal.setUpdateFrequencyForAll(50.0, velocity, accel, voltage, stator, supply);
    }

    @Override
    public void updateInputs(ElevatorInputs inputs) {
        StatusSignal.refreshAll(velocity, accel, voltage, stator, supply);
    }

    @Override
    public void setVoltage(double volts) {
        request = new VoltageOut(volts).withEnableFOC(true);
        talon.setControl(request);
    }

    @Override
    public void setTargetPosition(double setpoint) {
        targetPosition = setpoint;
    }
}

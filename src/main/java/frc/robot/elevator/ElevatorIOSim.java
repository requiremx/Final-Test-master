package frc.robot.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

public class ElevatorIOSim implements ElevatorIO {
    private DCMotorSim sim;
    private double kP = ElevatorConstants.kP;
    private double kI = ElevatorConstants.kI;
    private double kD = ElevatorConstants.kD;
    private double maxVel = ElevatorConstants.maxVel;
    private double maxAccel = ElevatorConstants.maxAccel;
    private ProfiledPIDController controller;
    private double targetPosition = 0.0;

    private LoggedNetworkNumber kPLog = new LoggedNetworkNumber("Elevator/Tuning/kP", kP);
    private LoggedNetworkNumber kILog = new LoggedNetworkNumber("Elevator/Tuning/kI", kI);
    private LoggedNetworkNumber kDLog = new LoggedNetworkNumber("Elevator/Tuning/kD", kD);
    private LoggedNetworkNumber maxVelLog = new LoggedNetworkNumber("Elevator/Tuning/Max Velocity", maxVel);
    private LoggedNetworkNumber maxAccelLog = new LoggedNetworkNumber("Elevator/Tuning/Max Acceleration", maxAccel);
    

    public ElevatorIOSim() {
        sim = new DCMotorSim(LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), 0.04, 1.0), DCMotor.getNEO(1));
        controller = new ProfiledPIDController(kP, kI, kD, new Constraints(maxVel, maxAccel));
    }

    @Override
    public void updateInputs(ElevatorInputs inputs) {
        sim.update(0.02);

        kP = kPLog.getAsDouble();
        kI = kILog.getAsDouble();
        kD = kDLog.getAsDouble();
        maxVel = maxVelLog.getAsDouble();
        maxAccel = maxAccelLog.getAsDouble();

        controller.setPID(kP, kI, kD);
        controller.setConstraints(new Constraints(maxVel, maxAccel));

        inputs.connected = true;
        inputs.velocity = MetersPerSecond.zero();
        inputs.accel = MetersPerSecondPerSecond.zero();
        inputs.currentPosition = 0.0;
        inputs.targetPosition = targetPosition;
        inputs.voltage = Volts.zero();
        inputs.stator = Amps.zero();
        inputs.supply = Amps.zero();
        inputs.temp = Celsius.zero();
    }

    @Override
    public void setTargetPosition(double setpoint) {
        targetPosition = setpoint;
    }
}

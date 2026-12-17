package frc.robot.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ElevatorIOSparkMax implements ElevatorIO {

    private SparkMax leftMotor;
    private SparkMax rightMotor;
    private SparkMaxConfig config;
    private SparkClosedLoopController controller;
    private RelativeEncoder encoder;

    private double targetPosition = 0.0;

    public ElevatorIOSparkMax(int leftID, int rightID) {
        leftMotor = new SparkMax(leftID, MotorType.kBrushless);
        rightMotor = new SparkMax(rightID, MotorType.kBrushless);
        config = new SparkMaxConfig();
        config.closedLoop.pid(ElevatorConstants.kP,ElevatorConstants.kI, ElevatorConstants.kD);
        //config.smartCurrentLimit(60);
        leftMotor.configure(config, 
        ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        config.follow(leftMotor, true);
        controller = leftMotor.getClosedLoopController();
        encoder = leftMotor.getEncoder();
        rightMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        encoder.setPosition(0.0);
    }

    @Override
    public void updateInputs(ElevatorInputs inputs) {
        inputs.targetPosition = targetPosition;
        inputs.velocity = MetersPerSecond.of(0);
        inputs.accel = MetersPerSecondPerSecond.of(0);
        inputs.voltage = Volts.of(leftMotor.getBusVoltage());
        inputs.supply = Amps.zero();
        inputs.temp = Celsius.of(leftMotor.getMotorTemperature());
    }

    @Override
    public void setVoltage(double volts) {
        leftMotor.setVoltage(volts);
    }

    public void stopMotor() {
        leftMotor.setVoltage(0.0);
    }

    @Override
    public void setTargetPosition(double setpoint) {
        targetPosition = setpoint;
        controller.setSetpoint(targetPosition, ControlType.kPosition);
    }
}

package frc.robot.elevator;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.elevator.ElevatorIO.ElevatorInputs;
import org.littletonrobotics.junction.AutoLogOutput;

public class Elevator extends SubsystemBase {
    private ElevatorIO io;
    private ElevatorInputsAutoLogged inputs;

    public Elevator(ElevatorIO io) {
        this.io = io;
        this.inputs = new ElevatorInputsAutoLogged();
    }

    public Command setTargetPosition(double setpoint) {
        return Commands.runOnce(() -> io.setTargetPosition(setpoint));
    }

    @Override
    public void periodic() {
        Logger.processInputs("Elevator", inputs);
        io.updateInputs(inputs);
    }
}

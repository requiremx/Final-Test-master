// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.elevator.Elevator;
import frc.robot.elevator.ElevatorIOSparkMax;
import frc.robot.elevator.ElevatorIOSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj.RobotBase;

public class RobotContainer {
  private final Elevator elevator;
  private final CommandXboxController controller = new CommandXboxController(0);

  public RobotContainer() {
    if (RobotBase.isReal()) {
      elevator = new Elevator(new ElevatorIOSparkMax(RobotMap.Elevator.ELEVATOR_LEFT_MOTOR, RobotMap.Elevator.ELEVATOR_RIGHT_MOTOR));
    } else {
      elevator = new Elevator(new ElevatorIOSim());
    }

    configureBindings();
  }

  private void configureBindings() {
    controller.x().whileTrue(elevator.setTargetPosition(1.2)).onFalse(elevator.setTargetPosition(0.0));
    controller.y().onTrue(elevator.setTargetPosition(0.6)).onFalse(elevator.setTargetPosition(0.0));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}

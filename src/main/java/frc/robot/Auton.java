// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import org.wpilibj.command.button.CommandXboxController;
import frc.robot.mechanisms.ArmMechanism;
import frc.robot.mechanisms.ShoulderMechanism;
import frc.robot.mechanisms.EndEffectorMechanism;
import frc.robot.commands.outtakeLower;
import frc.robot.commands.outtakeUpper;
import frc.robot.commands.intake;


@Autonomous
public class Auton implements OpMode {
  public Auton(Robot robot) {
  }
}

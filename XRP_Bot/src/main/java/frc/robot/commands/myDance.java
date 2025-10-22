// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class myDance extends Command {
  Drivetrain dt;
  Arm arm;
  
  /*
   * The timer variable over here is used to count how many times the command has been run. However, since we know that
   * each command is run every 20ms, and that in 1 second there are fifty 20ms intervals, we can calculate how long the command has been running
   * for.
   * 
   * For this use case, I wanted to make the robot move a cerain way after ever 3 seconds. Since i know that there are 150 twenty millisecond 
   * intervals in 3 seconds, I use that as my reference to make sure the nect if statement gets enacted. 
   */
  double time = 0;

  /** Creates a new myDance. */
  public myDance(Arm arm, Drivetrain dt) {
    this.dt = dt;
    this.arm= arm;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(arm,dt);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    dt.arcadeDrive(0, 0);
    dt.resetEncoders();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    /*
     * I can't use a while loop with this robot (that would be a lot easier!) because a while loop would register movements 
     * even in between those 20 ms intervals, which we do NOT want (the robot will stall). So, I just used a series of if statements to check what the value
     *  of the time variable is instead of simply just typing out the commands line by line. If i did that, the first command on the first line 
     * would just run forever. 
     */

    if (time <= 150) {
      dt.arcadeDrive(3,0);
      time++; 
      /* when you do ++ to a primitive number in java (int, double, long, short, etc), it just increments it additionally by 1. For ex, if I set 
      int x to 0, and i then did x++, it would just add 1 to the value, making x now 1. */  
    } else if (time > 150 && time <= 300) {
      dt.arcadeDrive(-3, 0);
      time++;
    } else if (time > 300 && time <= 450) {
      arm.setAngle(67);
      time++;
    } else if (time > 450 && time <= 600) {
      arm.setAngle(42);
      time++;
    } else if (time > 600) {
      time = 0; // i reset it to 0 so that i will loop itself. 
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    dt.arcadeDrive(0, 0);
    arm.setAngle(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

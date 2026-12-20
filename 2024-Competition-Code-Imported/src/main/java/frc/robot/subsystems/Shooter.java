// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.RobotContainer;

public class Shooter extends SubsystemBase {
  private RelativeEncoder relativeEncoder;
  private RelativeEncoder relativeEncoder2;
  public final SparkMax upperShooter;
  public final SparkMax lowerShooter;
  public double setPoint;
  public double upperRPM = 0;
  public double lowerRPM = 0;
  private double intakePower = 0;

  private double upperP = 0.0001;
  private double upperI = 0.000001;
  private double lowerP = 0.0001;
  private double lowerI = 0.000001;
  private double intakeP = 0.001;
  private double intakeI = 0.000001;

  private double upperFeedforward = 1.0/6100.0;
  private double lowerFeedforward = 1.0/6100.0;
  private double intakeFeedForward = 1.0/6100.0;

  public SparkClosedLoopController upperController;
  public SparkClosedLoopController lowerController;
  public SparkClosedLoopController intakeController;

  private RelativeEncoder intakeEncoder;
  public final SparkMax intakeMax;
  //private double power = 0;
  DigitalInput shooterBeamBreak;
  DigitalInput intakeBeamBreak;

  // Creates a new Shooter.
  public Shooter() {
    shooterBeamBreak = new DigitalInput(Constants.IntakeConstants.shooterBeamBreak);
    intakeBeamBreak = new DigitalInput(Constants.IntakeConstants.intakeBeamBreak);

    upperShooter = new SparkMax(Constants.ShooterConstants.upperShooter, MotorType.kBrushless);
    lowerShooter = new SparkMax(Constants.ShooterConstants.lowerShooter, MotorType.kBrushless);
    intakeMax = new SparkMax(Constants.IntakeConstants.feederMax, MotorType.kBrushless);

    // Configure upper shooter
    SparkMaxConfig upperConfig = new SparkMaxConfig();
    upperConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ModuleConstants.driveCurrentLimit)
        .inverted(false);
    upperConfig.closedLoop
        .p(upperP)
        .i(upperI)
        .d(0);
    upperConfig.closedLoop.feedForward
        .kV(upperFeedforward);
    upperShooter.configure(upperConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Configure lower shooter
    SparkMaxConfig lowerConfig = new SparkMaxConfig();
    lowerConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ModuleConstants.driveCurrentLimit)
        .inverted(true);
    lowerConfig.closedLoop
        .p(lowerP)
        .i(lowerI)
        .d(0);
    lowerConfig.closedLoop.feedForward
        .kV(lowerFeedforward);
    lowerShooter.configure(lowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Configure intake
    SparkMaxConfig intakeConfig = new SparkMaxConfig();
    intakeConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ModuleConstants.driveCurrentLimit)
        .inverted(true);
    intakeConfig.closedLoop
        .p(intakeP)
        .i(intakeI)
        .d(0);
    intakeConfig.closedLoop.feedForward
        .kV(intakeFeedForward);
    intakeMax.configure(intakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    relativeEncoder = upperShooter.getEncoder();
    relativeEncoder2 = lowerShooter.getEncoder();
    intakeEncoder = intakeMax.getEncoder();

    upperController = upperShooter.getClosedLoopController();
    lowerController = lowerShooter.getClosedLoopController();
    intakeController = intakeMax.getClosedLoopController();
  }



  public double getUpperRPM(){
    return relativeEncoder.getVelocity();
  }
  public double getLowerRPM(){
    return relativeEncoder2.getVelocity();
  }

  public void resetlowerShooter(){
    relativeEncoder.setPosition(0);
  }
   public void resetupperShooter(){
    relativeEncoder2.setPosition(0);
  }

  public void resetIntakeEncoder(){
    intakeEncoder.setPosition(0);
  }

  public void setupperSpeed(double setPoint){
    upperController.setSetpoint(setPoint, ControlType.kVelocity);
  }
  public void setlowerSpeed(double setPoint){
    lowerController.setSetpoint(setPoint, ControlType.kVelocity);
    }

  public void setintakeSpeed(double setPoint){
    intakeController.setSetpoint(setPoint, ControlType.kVelocity);
    }


  public void setNeoSpeed(double speed){
    upperShooter.setVoltage(speed*12.0);
  }

  public boolean getShooterBeam(){
    return !shooterBeamBreak.get();
  }
   public boolean getIntakeBeam(){
     return !intakeBeamBreak.get();
  }

  public double getIntakeRPM(){
    return intakeEncoder.getVelocity();
  }

  public void setFeedSimple(double setPoint){
    intakeMax.set(setPoint);
  }

  public boolean setpointReached(double currentRPM, double setpoint){
    return (Math.abs(currentRPM-setpoint) <= 10);
  }

  public void setUpperRPM(int val){
    this.upperRPM = val;
  }

  public void setLowerRPM(int val){
    this.lowerRPM = val;
  }

  public void setIntakePower(double val){
    this.intakePower = val;
  }

  public void shootBoth(int upperRPM, int lowerRPM){
    setupperSpeed(upperRPM);
    setlowerSpeed(lowerRPM);
    setFeedSimple(1.0);
  }

  @Override
  public void periodic() {

    //Stop all motors
    // if(RobotContainer.getIntakeJoy().getRawButtonPressed(2)){
    //   upperRPM = 0;
    //   lowerRPM = 0;
    //   intakePower = 0;
    // }

    // Shoots
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(18)){ //shoot
      intakePower = 1.0;
    }

    // Gets shooter wheels up to speed for speaker (untested)
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(1)){ //prep flywheels for speaker
      upperRPM = 4000;
      lowerRPM = 4000;
    }

    // Gets shooter wheels up to speed for amp (tested but could be improved)
    // Works when the robot is aligned right in front of amp
     if(RobotContainer.getIntakeJoy().getRawButtonPressed(2)){ //prep flywheels for shooting into amp
      upperRPM = 120;
      lowerRPM = 80;
    }

    // Increment intake speed
     if(RobotContainer.getIntakeJoy().getRawButtonPressed(7)){
      intakePower += 0.1;
    }

    // Decrement intake speed
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(8)){
      intakePower -= 0.1;
    }

    // Increment upper shooter RPM
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(9)){
      upperRPM += 100;
    }

    // Decrement upper shooter RPM
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(10)){
      upperRPM -= 100;
    }

    // Increment lower shooter RPM
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(11)){
      lowerRPM += 100;
    }

    // Decrement lower shooter RPM
    if(RobotContainer.getIntakeJoy().getRawButtonPressed(12)){
      lowerRPM -= 100;
    }

    setupperSpeed(upperRPM);
    setlowerSpeed(lowerRPM);
    setFeedSimple(intakePower);

    SmartDashboard.putNumber("upper rpm", (int) getUpperRPM());
    SmartDashboard.putNumber("lower rpm", (int) getLowerRPM());
    SmartDashboard.putNumber("intake RPM", (int) getIntakeRPM());

    SmartDashboard.putNumber("Desired upper rpm", this.upperRPM);
    SmartDashboard.putNumber("Desired lower rpm", this.lowerRPM);
    SmartDashboard.putNumber("Desired intake RPM", this.intakePower);

    SmartDashboard.putBoolean("shooterBeamBreak", getShooterBeam());
    SmartDashboard.putBoolean("intakeBeamBreak", getIntakeBeam());
    // This method will be called once per scheduler run

    SmartDashboard.putBoolean("Upper Setpoint Reached", setpointReached(getUpperRPM(), upperRPM));
    SmartDashboard.putBoolean("Lower Setpoint Reached", setpointReached(getLowerRPM(), lowerRPM));
  }
}

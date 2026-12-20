// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.Constants.ModuleConstants;

/**
 * Implements the SwerveModuleIO interface with two SparkFlexes. Uses a
 * CANcoder for turning and PID control using the 20 ms controller provided by
 * WPILib.
 *
 * @author Aric Volman
 */
public class SwerveModuleIOCANCoder implements SwerveModuleIO {
    private SparkFlex driveSparkMax;
    private SparkFlex turnSparkMax;

    private SparkClosedLoopController drivePID;
    private PIDController turnPID;

    private RelativeEncoder driveEncoder;
    private CANcoder turnEncoder;

    // Variables to store voltages of motors - REV stuff doesn't like getters
    private double driveVolts = 0.0;
    private double turnVolts = 0.0;

    double offset;

    // Object to hold swerve module state
    private SwerveModuleState state = new SwerveModuleState(0.0, new Rotation2d(0.0));

    private int num = 0;

    /**
     * @param num               Module number
     * @param driveID           CAN ID for drive motor
     * @param turnID            CAN ID for turn motor
     * @param turnCANCoderID    CAN ID for CANcoder
     * @param turnEncoderOffset Offset in degrees for module (from -180 to 180)
     * @author Aric Volman
     */
    public SwerveModuleIOCANCoder(int num, int driveID, int turnID, int turnCANCoderID, double turnEncoderOffset,
            boolean invert) {

        turnEncoder = new CANcoder(turnCANCoderID);

        offset = turnEncoderOffset;

        // Construct SparkFlexes
        driveSparkMax = new SparkFlex(driveID, MotorType.kBrushless);
        turnSparkMax = new SparkFlex(turnID, MotorType.kBrushless);

        // Configure CANcoder
        CANcoderConfiguration canCoderConfig = new CANcoderConfiguration();
        // AbsoluteSensorDiscontinuityPoint = 0.5 gives [-0.5, 0.5) range in rotations = [-180, 180) degrees
        canCoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        canCoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        turnEncoder.getConfigurator().apply(canCoderConfig);

        turnPID = new PIDController(Constants.ModuleConstants.turnkP, 0, 0);

        // Configure drive motor
        SparkFlexConfig driveConfig = new SparkFlexConfig();
        driveConfig
            .inverted(invert)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(ModuleConstants.driveCurrentLimit);
        driveConfig.encoder
            .positionConversionFactor(ModuleConstants.drivingEncoderPositionFactor)
            .velocityConversionFactor(ModuleConstants.drivingEncoderVelocityPositionFactor);
        driveConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(ModuleConstants.drivekP)
            .i(ModuleConstants.drivekI)
            .d(ModuleConstants.drivekD)
            .outputRange(-1, 1);
        driveConfig.closedLoop.feedForward
            .kV(ModuleConstants.drivekF);
        driveSparkMax.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Configure turn motor
        SparkFlexConfig turnConfig = new SparkFlexConfig();
        turnConfig
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(ModuleConstants.turnCurrentLimit);
        turnSparkMax.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        driveEncoder = driveSparkMax.getEncoder();
        drivePID = driveSparkMax.getClosedLoopController();

        driveEncoder.setPosition(0);

        turnPID.setP(Constants.ModuleConstants.turnkP);
        turnPID.setI(Constants.ModuleConstants.turnkI);
        turnPID.setD(Constants.ModuleConstants.turnkD);

        // Continuous input jumping from 0 to 2*PI
        // Not advisable for Derivative constant
        turnPID.enableContinuousInput(-Math.PI, Math.PI);

        this.state.angle = new Rotation2d(getTurnPositionInRad());

        this.num = num;

    }

    public double getTurnPositionInRad() {
        // Phoenix 6: getAbsolutePosition() returns rotations, multiply by 360 to get degrees
        return Units.degreesToRadians(turnEncoder.getAbsolutePosition().getValueAsDouble() * 360.0 - offset);
    }

    public void setDesiredState(SwerveModuleState state) {
        // Optimize state so that movement is minimized
        state.optimize(new Rotation2d(getTurnPositionInRad()));

        // Cap setpoints at max speeds for safety
        state.speedMetersPerSecond = MathUtil.clamp(state.speedMetersPerSecond,
                -Constants.ModuleConstants.maxFreeWheelSpeedMeters, Constants.ModuleConstants.maxFreeWheelSpeedMeters);

        // Set reference of drive motor's PIDF internally in SPARK
        // This automagically updates at a 1 KHz rate
        drivePID.setSetpoint(state.speedMetersPerSecond, ControlType.kVelocity);

        // Set setpoint of WPILib PID controller for turning
        this.turnPID.setSetpoint(state.angle.getRadians());

        // Calculate PID in motor power (from -1.0 to 1.0)
        double turnOutput = MathUtil.clamp(this.turnPID.calculate(getTurnPositionInRad()), -1.0, 1.0);

        // Set voltage of SPARK
        turnSparkMax.setVoltage(turnOutput * 12.0);

        // Set internal state as passed-in state
        this.state = state;

    }

    public SwerveModuleState getDesiredState() {
        // Returns module state
        return this.state;
    }

    public SwerveModuleState getActualModuleState() {
        double velocity = this.driveEncoder.getVelocity();
        double rotation = this.getTurnPositionInRad();
        return new SwerveModuleState(velocity, Rotation2d.fromRadians(rotation));
    }

    public void setDriveVoltage(double volts) {
        driveSparkMax.setVoltage(volts);
        this.driveVolts = volts;
    }

    public void setTurnVoltage(double volts) {
        turnSparkMax.setVoltage(volts);
        this.turnVolts = volts;
    }

    public void setDriveBrakeMode(boolean enable) {
        SparkFlexConfig config = new SparkFlexConfig();
        config.idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast);
        driveSparkMax.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void setTurnBrakeMode(boolean enable) {
        SparkFlexConfig config = new SparkFlexConfig();
        config.idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast);
        turnSparkMax.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public SwerveModulePosition getPosition() {
        double position = driveEncoder.getPosition();
        double rotation = this.getTurnPositionInRad();
        return new SwerveModulePosition(position, new Rotation2d(rotation));
    }

    public void resetEncoders() {
        // Resets only drive encoder
        driveEncoder.setPosition(0.0);
    }

    public void updateTelemetry() {
        SmartDashboard.putNumber("Max Free Speed", ModuleConstants.maxFreeWheelSpeedMeters);
        SmartDashboard.putNumber("Wheel Displacement #" + this.num, getPosition().distanceMeters);

        // Show turning position and setpoints
        SmartDashboard.putNumber("Turn Pos Degrees #" + this.num,
                Units.radiansToDegrees(getTurnPositionInRad()));
        SmartDashboard.putNumber("Raw Turn Pos #" + num, getTurnPositionInRad());
        SmartDashboard.putNumber("Setpoint Turn Pos #" + this.num, state.angle.getRadians());

        // Show driving velocity and setpoints
        SmartDashboard.putNumber("Drive Vel #" + this.num, driveEncoder.getVelocity());
        SmartDashboard.putNumber("Setpoint Drive Vel #" + this.num, state.speedMetersPerSecond);

        // Output of driving
        SmartDashboard.putNumber("Turn Volts #" + this.num, this.turnVolts);
        SmartDashboard.putNumber("Drive Volts #" + this.num, this.driveVolts);

        // Get RPMs - Phoenix 6: getVelocity() returns rotations/sec
        SmartDashboard.putNumber("Turn RPM #" + this.num, turnEncoder.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putNumber("Drive RPS #" + this.num,
                driveEncoder.getVelocity() / Constants.ModuleConstants.drivingEncoderPositionFactor);

        // Phoenix 6: getAbsolutePosition() returns rotations, multiply by 360 for degrees
        SmartDashboard.putNumber("Raw CanCODER #" + this.num, turnEncoder.getAbsolutePosition().getValueAsDouble() * 360.0);

    }

    public int getNum() {
        return num;
    }

}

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
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.Constants.ModuleConstants;

/**
 * Implements the SwerveModuleIO interface with two SparkMaxes. Uses a
 * CANcoder for turning and PID control using the 1 KHz controller provided by
 * REV.
 *
 * @author Aric Volman
 */
public class SwerveModuleIOSparkMax implements SwerveModuleIO {
    private SparkMax driveSparkMax;
    private SparkMax turnSparkMax;

    private SparkClosedLoopController drivePID;
    private SparkClosedLoopController turnPID;

    private RelativeEncoder driveEncoder;
    private RelativeEncoder turnEncoder;

    private CANcoder canCoder;

    // Variables to store voltages of motors - REV stuff doesn't like getters
    private double driveVolts = 0.0;
    private double turnVolts = 0.0;

    // Angular offset of module - MAKE SURE CANCODER IS [-180, 180)
    private double offset = 0.0;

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
    public SwerveModuleIOSparkMax(int num, int driveID, int turnID, int turnCANCoderID, double turnEncoderOffset,
            boolean invert) {

       offset = turnEncoderOffset;

       canCoder = new CANcoder(turnCANCoderID);
       driveSparkMax = new SparkMax(driveID, MotorType.kBrushless);
       turnSparkMax = new SparkMax(turnID, MotorType.kBrushless);

       configCANCoder();
       configDriveMotor(invert);
       configTurnMotor();

       driveEncoder.setPosition(0);

       // Offsets the position of the CANcoder via an offset and initializes the turning encoder
       // Phoenix 6 getAbsolutePosition() returns rotations, multiply by 360 to get degrees
       turnEncoder.setPosition(Units.degreesToRadians(canCoder.getAbsolutePosition().getValueAsDouble() * 360.0 - offset));
       state.angle = new Rotation2d(turnEncoder.getPosition());

       this.num = num;

    }

    public void configCANCoder() {
        CANcoderConfiguration config = new CANcoderConfiguration();
        // AbsoluteSensorDiscontinuityPoint = 0.5 gives [-0.5, 0.5) range in rotations = [-180, 180) degrees
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5;
        config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
        canCoder.getConfigurator().apply(config);
    }

    public void configDriveMotor(boolean invert) {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(invert)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(ModuleConstants.driveCurrentLimit)
            .voltageCompensation(12.0);
        config.encoder
            .positionConversionFactor(ModuleConstants.drivingEncoderPositionFactor)
            .velocityConversionFactor(ModuleConstants.drivingEncoderVelocityPositionFactor);
        config.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .p(ModuleConstants.drivekP)
            .i(ModuleConstants.drivekI)
            .d(ModuleConstants.drivekD)
            .outputRange(-1, 1);
        config.closedLoop.feedForward
            .kV(ModuleConstants.drivekF);

        driveSparkMax.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        driveEncoder = driveSparkMax.getEncoder();
        drivePID = driveSparkMax.getClosedLoopController();
    }

    public void configTurnMotor() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(true) // MK4i is inverted
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(ModuleConstants.turnCurrentLimit);
        config.encoder
            .positionConversionFactor(ModuleConstants.turningEncoderPositionFactor)
            .velocityConversionFactor(ModuleConstants.turningEncoderVelocityFactor);
        config.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            .positionWrappingEnabled(true)
            .positionWrappingInputRange(-Math.PI, Math.PI)
            .p(Constants.ModuleConstants.turnkP)
            .i(Constants.ModuleConstants.turnkI)
            .d(Constants.ModuleConstants.turnkD)
            .outputRange(-1, 1);

        turnSparkMax.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        turnEncoder = turnSparkMax.getEncoder();
        turnPID = turnSparkMax.getClosedLoopController();
    }

    public double getTurnPositionInRad() {
        // Position should be already offsetted in constructor
        // Modulus places measurement of relative encoder in absolute coordinates (-180 to 180 scope)
        return MathUtil.angleModulus(turnEncoder.getPosition());
    }

    public void setDesiredState(SwerveModuleState state) {
        // Optimize state so that movement is minimized
        state.optimize(new Rotation2d(getTurnPositionInRad()));

        // Cap setpoints at max speeds for safety
        state.speedMetersPerSecond = MathUtil.clamp(state.speedMetersPerSecond,
                -Constants.ModuleConstants.maxFreeWheelSpeedMeters, Constants.ModuleConstants.maxFreeWheelSpeedMeters);

        // Set reference of drive motor's PIDF internally in SPARK MAX
        // This automagically updates at a 1 KHz rate
        drivePID.setSetpoint(state.speedMetersPerSecond, ControlType.kVelocity);

        // Set setpoint of turning PID controller
        // The built-in position wrapping should handle any discontinuity around the -180 to 180 range if needed
        turnPID.setSetpoint(state.angle.getRadians(), ControlType.kPosition);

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
        SparkMaxConfig config = new SparkMaxConfig();
        config.idleMode(enable ? IdleMode.kBrake : IdleMode.kCoast);
        driveSparkMax.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void setTurnBrakeMode(boolean enable) {
        SparkMaxConfig config = new SparkMaxConfig();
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

        // ESSENTIAL TELEMETRY
        // Show turning position and setpoints
        SmartDashboard.putNumber("Turn Pos Deg #" + this.num, Units.radiansToDegrees(getTurnPositionInRad()));
        // Show driving velocity
        SmartDashboard.putNumber("Drive Vel #" + this.num, driveEncoder.getVelocity());

        // NON-ESSENTIAL TELEMETRY
        if (Constants.currentRobot.enableSwerveMotorTelemetry) {

            // Show driving velocity setpoints
            SmartDashboard.putNumber("Setpoint Drive Vel #" + this.num, state.speedMetersPerSecond);

            // Show turning position and setpoints
            SmartDashboard.putNumber("Radian Turn Pos #" + num, getTurnPositionInRad());
            SmartDashboard.putNumber("Rad Setpoint Turn Pos #" + this.num, state.angle.getRadians());
            SmartDashboard.putNumber("Setpoint Turn Pos Deg #" + this.num, Units.radiansToDegrees(state.angle.getRadians()));

            // Get RPMs
            SmartDashboard.putNumber("Turn RPM #" + this.num, (turnEncoder.getVelocity() / 360.0) * 60.0);
            SmartDashboard.putNumber("Drive RPS #" + this.num,
                    driveEncoder.getVelocity() / Constants.ModuleConstants.drivingEncoderPositionFactor);
            // Phoenix 6: getAbsolutePosition() returns rotations, multiply by 360 for degrees
            SmartDashboard.putNumber("CANCoder #" + this.num, canCoder.getAbsolutePosition().getValueAsDouble() * 360.0);
            SmartDashboard.putNumber("Drive Motor Voltage #" + this.num, driveSparkMax.getAppliedOutput());

            // Output of driving
            SmartDashboard.putNumber("Turn Volts #" + this.num, this.turnVolts);
            SmartDashboard.putNumber("Drive Volts #" + this.num, this.driveVolts);

            // Get Wheel Displacement
            SmartDashboard.putNumber("Wheel Displacement #" + this.num, getPosition().distanceMeters);

        }



    }

    public int getNum() {
        return num;
    }

}

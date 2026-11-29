// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.subsystems;

import edu.wpi.first.units.BaseUnits;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.*;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.util.Util;
import frc.lib.util.HomingHelper;
import frc.lib.util.HomingHelper.HomingConfig;

import java.util.Optional;
import java.util.function.Supplier;

/**
 * Base subsystem for any subsystem that uses motors and requires precise
 * position control.
 */
public class AngularPositionSubsystem extends MotorSubsystem {
  protected final Angle epsilonThreshold;

  private final Optional<HomingHelper<Angle, AngularVelocity>> homingHelper;

  /**
   * Creates a *non-homing* AngularPositionSubsystem with a MotorIO, name for
   * telemetry, and threshold
   * for differences in measurement.
   *
   * @param ioSupplier       MotorIO supplier for the subsystem, discarded if in
   *                         replay.
   * @param name             Name for telemetry.
   * @param gearRatio        Gear ratio for the subsystem.
   * @param epsilonThreshold Acceptable error range for position.
   */
  public AngularPositionSubsystem(
      Supplier<MotorIO> ioSupplier, String name, double gearRatio, Angle epsilonThreshold) {
    this(ioSupplier, name, gearRatio, epsilonThreshold, null);
  }

  /**
   * Creates a *homing* AngularPositionSubsystem with a MotorIO, name for telemetry,
   * and threshold for
   * differences in measurement.
   *
   * @param ioSupplier       MotorIO supplier for the subsystem, discarded if in
   *                         replay.
   * @param name             Name for telemetry.
   * @param gearRatio        Gear ratio for the subsystem.
   * @param epsilonThreshold Acceptable error range for position.
   * @param config           Homing configuration.
   */
  public AngularPositionSubsystem(
      Supplier<MotorIO> ioSupplier,
      String name,
      double gearRatio,
      Angle epsilonThreshold,
      HomingConfig<Angle, AngularVelocity> config) {
    super(ioSupplier, name, gearRatio);
    this.epsilonThreshold = epsilonThreshold;
    this.homingHelper = config == null
        ? Optional.empty()
        : Optional.of(
            HomingHelper.forAngular(
                config,
                epsilonThreshold,
                this::getPosition,
                this::getVelocity,
                this::getSetpoint,
                this::getSetpointDoubleInUnits,
                this::applySetpoint,
                pos -> applySetpoint(Setpoint.withPositionSetpoint(pos.times(gearRatio))),
                this::setCurrentPosition,
                this::useSoftLimits));
  }

  @Override
  public void periodic() {
    super.periodic();
    homingHelper.ifPresent(HomingHelper::update);
  }

  /**
   * Determines whether the currently set setpoint is near subsystem's home
   * position.
   *
   * @return True if setpoint is near the home position, false if not.
   */
  public boolean setpointNearHome() {
    return homingHelper.map(HomingHelper::setpointNearHome).orElse(false);
  }

  /**
   * Determines whether the subsystem is near it's homing position.
   *
   * @return True if currently near home position, false if not.
   */
  public boolean nearHomingLocation() {
    return homingHelper.map(HomingHelper::nearHomingLocation).orElse(false);
  }

  /**
   * Determines whether the subsystem is currently homing.
   * 
   * @return True if currently homing, false if not.
   */
  public boolean isHoming() {
    return homingHelper.map(HomingHelper::isHoming).orElse(false);
  }

  /**
   * Determines whether the subsystem is near its position setpoint.
   *
   * @return True if currently near setpoint, false if not. Returns false if not
   *         in position
   *         control.
   */
  public boolean nearPositionSetpoint() {
    return (getSetpoint().mode.isPositionControl())
        && nearPosition(BaseUnits.AngleUnit.of(getSetpoint().baseUnits / gearRatio));
  }

  /**
   * Gets the current setpoint value of the MotorIO using units of the MotorIO.
   *
   * @return Setpoint in mechanism units.
   */
  public double getSetpointDoubleInUnits() {
    return io.getSetpointDoubleInUnits() / gearRatio;
  }

  /**
   * Determines whether the subsystem is near a given position.
   *
   * @param mechanismPosition Position to compare to, in mechanism units (i.e.
   *                          accounting for gear
   *                          ratio).
   * @return True if near provided position, false if not.
   */
  public boolean nearPosition(Angle mechanismPosition) {
    return Util.epsilonEquals(
        getPosition().in(BaseUnits.AngleUnit),
        mechanismPosition.in(BaseUnits.AngleUnit),
        epsilonThreshold.in(BaseUnits.AngleUnit));
  }

  /**
   * Applies a setpoint to the MotorIO and notifies the HomingHelper if present.
   * 
   * @param setpoint Setpoint to apply.
   */
  @Override
  public void applySetpoint(Setpoint setpoint) {
    super.applySetpoint(setpoint);
    homingHelper.ifPresent(HomingHelper::onSetpointApplied);
  }

  /**
   * Creates a Command that waits until the mechanism is near a given position.
   *
   * @param mechanismPosition Position to evaluate proximity to, in mechanism
   *                          units (i.e. accounting
   *                          for gear ratio).
   * @return A wait command.
   */
  public Command waitForPositionCommand(Angle mechanismPosition) {
    return Commands.waitUntil(
        () -> {
          return nearPosition(mechanismPosition);
        });
  }

  /**
   * Creates a Command that sets the mechanism to a setpoint and then waits until
   * the mechanism is at
   * the setpoint position.
   *
   * @param mechanismPosition Position to evaluate proximity to, in mechanism
   *                          units (i.e. accounting
   *                          for gear ratio).
   * @return A new Command to apply setpoint and wait.
   */
  public Command setpointCommandWithWait(Setpoint setpoint) {
    return waitForPositionCommand(BaseUnits.AngleUnit.of(setpoint.baseUnits / gearRatio))
        .deadlineFor(setpointCommand(setpoint));
  }

  /**
   * Builds a position Setpoint from a target mechanism Angle (accounts for gear ratio).
   *
   * @param mechanismPosition Target angle of the mechanism.
   * @return Setpoint for the target position.
   */
  public Setpoint positionSetpoint(Angle mechanismPosition) {
    return Setpoint.withPositionSetpoint(mechanismPosition.times(gearRatio));
  }

  /**
   * Enables or disables soft limits.
   *
   * @param enable True to enable, soft to disable.
   */
  public void useSoftLimits(boolean enable) {
    io.useSoftLimits(enable);
  }

  /**
   * Sets neutral mode to brake or coast.
   *
   * @param wantsBrake True for brake, false for coast.
   */
  public void setNeutralBrake(boolean wantsBrake) {
    io.setNeutralBrake(wantsBrake);
  }

  /**
   * Set's the mechanism's current location as a given position.
   *
   * @param mechanismPosition the mechanism's position to set location as, in
   *                          mechanism units (i.e.
   *                          accounting for gear ratio).
   */
  public void setCurrentPosition(Angle position) {
    io.setCurrentPosition(position.times(gearRatio));
  }
}

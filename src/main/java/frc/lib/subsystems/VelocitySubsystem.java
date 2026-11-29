// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.subsystems;

import edu.wpi.first.units.BaseUnits;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.util.Util;
import frc.lib.util.Util.DistanceAngleConverter;

import java.util.Optional;
import java.util.function.Supplier;

/** Base subsystem for any subsystem that uses motors and requires precise velocity control. */
public class VelocitySubsystem extends MotorSubsystem {
  protected final AngularVelocity epsilonThreshold;
  private final Optional<DistanceAngleConverter> distanceAngleConverter;

  /**
   * Creates a VelocitySubsystem with a MotorIO, name for telemetry, gear ratio, and threshold for
   * differences in measurement.
   *
   * @param ioSupplier MotorIO supplier for the subsystem, discarded if in replay.
   * @param name Name for telemetry.
   * @param gearRatio Gear ratio for the subsystem.
   * @param epsilonThreshold Acceptable error range for velocity.
   */
  public VelocitySubsystem(
      Supplier<MotorIO> ioSupplier,
      String name,
      double gearRatio,
      AngularVelocity epsilonThreshold) {
    super(ioSupplier, name, gearRatio);
    this.epsilonThreshold = epsilonThreshold;
    this.distanceAngleConverter = Optional.empty();
  }

  /**
    * Creates a VelocitySubsystem with a MotorIO, name for telemetry, gear ratio, threshold for
    * differences in measurement, and a distance-angle converter for surface velocity calculations.
    *
    * @param ioSupplier MotorIO supplier for the subsystem, discarded if in replay.
    * @param name Name for telemetry.
    * @param gearRatio Gear ratio for the subsystem.
    * @param epsilonThreshold Acceptable error range for velocity.
    * @param distanceAngleConverter Distance-angle converter for converting between surface and angular velocities.
   */
  public VelocitySubsystem(
      Supplier<MotorIO> ioSupplier,
      String name,
      double gearRatio,
      AngularVelocity epsilonThreshold,
      DistanceAngleConverter distanceAngleConverter) {
    super(ioSupplier, name, gearRatio);
    this.epsilonThreshold = epsilonThreshold;
    this.distanceAngleConverter = Optional.of(distanceAngleConverter);
  }

  /**
   * Creates a VelocitySubsystem with a MotorIO, name for telemetry, gear ratio, surface velocity threshold, and a distance-angle converter for surface velocity calculations.
   * @param ioSupplier MotorIO supplier for the subsystem, discarded if in replay.
   * @param name Name for telemetry.
   * @param gearRatio Gear ratio for the subsystem.
   * @param surfaceEpsilonThreshold Acceptable error range for surface velocity.
   * @param distanceAngleConverter Distance-angle converter for converting between surface and angular velocities.
   */
  public VelocitySubsystem(
      Supplier<MotorIO> ioSupplier,
      String name,
      double gearRatio,
      LinearVelocity surfaceEpsilonThreshold,
      DistanceAngleConverter distanceAngleConverter) {
    super(ioSupplier, name, gearRatio);
    this.epsilonThreshold = distanceAngleConverter.toAngularVelocity(surfaceEpsilonThreshold);
    this.distanceAngleConverter = Optional.of(distanceAngleConverter);
  }

  /**
   * Gets the last read surface velocity of the subsystem's main motor, if a distance-angle converter is provided.
   * 
   * @return Surface velocity of the subsystem, in linear units.
   * @throws IllegalStateException if no distance-angle converter was provided.
   */
  public LinearVelocity getSurfaceVelocity() {
    if (distanceAngleConverter.isEmpty()) {
      throw new IllegalStateException(
          "Cannot get surface velocity without a distance-angle converter.");
    }
    return distanceAngleConverter.get().toLinearVelocity(getVelocity());
  }


  /**
   * Gets whether or not the subsystem is within an acceptable threshold of a provided velocity.
   *
   * @param velocity Velocity to check proximity to, in mechanism units (i.e. accounting for gear
   *     ratio).
   * @return Whether the subsystem is acceptably near the given velocity.
   */
  public boolean nearVelocity(AngularVelocity velocity) {
    return Util.epsilonEquals(
        velocity.baseUnitMagnitude(),
        getVelocity().baseUnitMagnitude(),
        epsilonThreshold.baseUnitMagnitude());
  }

  /** 
   * If a distance-angle converter is provided, gets whether or not the subsystem is within an acceptable threshold of a provided surface velocity.
   * 
   * @param velocity Surface velocity to check proximity to, in linear units.
   * @return Whether the subsystem is acceptably near the given surface velocity.
   * @throws IllegalStateException if no distance-angle converter was provided.
   */
  public boolean nearSurfaceVelocity(LinearVelocity velocity) {
    if (distanceAngleConverter.isEmpty()) {
      throw new IllegalStateException(
          "Cannot check surface velocity without a distance-angle converter.");
    }
    return Util.epsilonEquals(
        distanceAngleConverter.get()
            .toAngularVelocity(velocity)
            .baseUnitMagnitude(),
        getVelocity().baseUnitMagnitude(),
        epsilonThreshold.baseUnitMagnitude());
  }

  /**
   * Helper method to create a Setpoint with a surface velocity setpoint, if a distance-angle converter is provided.
   * The underlying setpoint will still be in angular velocity, converted from the provided surface velocity.
   * @param velocity Surface velocity to set as the setpoint, in linear units.
   * @return The created setpoint.
   * @throws IllegalStateException if no distance-angle converter was provided.
   */
  public Setpoint surfaceVelocitySetpoint(LinearVelocity velocity) {
    if (distanceAngleConverter.isEmpty()) {
      throw new IllegalStateException(
          "Cannot set surface velocity without a distance-angle converter.");
    }
    return Setpoint.withVelocitySetpoint(
        distanceAngleConverter.get().toAngularVelocity(velocity).times(gearRatio));
  }

  /**
   * Helper method to create a Setpoint with a target mechanism AngularVelocity (accounts for gear ratio).
   *
   * @param mechanismVelocity Target angular velocity of the mechanism.
   * @return The created setpoint.
   */
  public Setpoint angularVelocitySetpoint(AngularVelocity mechanismVelocity) {
    return Setpoint.withVelocitySetpoint(mechanismVelocity.times(gearRatio));
  }

  /**
   * Gets whether or not the subsystem is within an acceptable threshold of its velocity setpoint.
   *
   * @return Whether the subsystem is acceptably near its velocity setpoint. Returns false if not
   *     in velocity control mode.
   */
  public boolean spunUp() {
    return io.getSetpoint().mode.isVelocityControl() && nearVelocity(
            BaseUnits.AngleUnit.per(BaseUnits.TimeUnit).of(io.getSetpoint().baseUnits / gearRatio));
  }
}

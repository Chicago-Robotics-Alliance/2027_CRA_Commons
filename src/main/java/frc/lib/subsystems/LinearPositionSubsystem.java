package frc.lib.subsystems;

import java.util.Optional;
import java.util.function.Supplier;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.util.HomingHelper;
import frc.lib.util.HomingHelper.HomingConfig;
import frc.lib.util.Util;
import frc.lib.util.Util.DistanceAngleConverter;

/** Base subsystem for any subsystem that uses motors for linear position control. */
public class LinearPositionSubsystem extends MotorSubsystem {
  protected final DistanceAngleConverter converter;
  protected final Distance epsilonThreshold;
  private final Optional<HomingHelper<Distance, LinearVelocity>> homingHelper;

  /** Creates a *non-homing* LinearPositionSubsystem.
   * 
   * @param ioSupplier MotorIO supplier for the subsystem, discarded if in replay.
   * @param name Name for telemetry.
   * @param gearRatio Gear ratio for the subsystem.
   * @param converter Distance-angle converter for converting between linear and angular measurements.
   * @param epsilonThreshold Acceptable error range for position.
   */
  public LinearPositionSubsystem(
      Supplier<MotorIO> ioSupplier,
      String name,
      double gearRatio,
      DistanceAngleConverter converter,
      Distance epsilonThreshold) {
    this(ioSupplier, name, gearRatio, converter, epsilonThreshold, null);
  }

  /** Creates a *homing* LinearPositionSubsystem.
   * 
   * @param ioSupplier MotorIO supplier for the subsystem, discarded if in replay.
   * @param name Name for telemetry.
   * @param gearRatio Gear ratio for the subsystem.
   * @param converter Distance-angle converter for converting between linear and angular measurements.
   * @param epsilonThreshold Acceptable error range for position.
   * @param config Homing configuration.
   */
  public LinearPositionSubsystem(
      Supplier<MotorIO> ioSupplier,
      String name,
      double gearRatio,
      DistanceAngleConverter converter,
      Distance epsilonThreshold,
      HomingConfig<Distance, LinearVelocity> config) {
    super(ioSupplier, name, gearRatio);
    this.converter = converter;
    this.epsilonThreshold = epsilonThreshold;
    this.homingHelper =
        config == null
            ? Optional.empty()
            : Optional.of(
                HomingHelper.forLinear(
                    config,
                    epsilonThreshold,
                    this::getLinearPosition,
                    this::getLinearVelocity,
                    this::getSetpoint,
                    () ->
                        converter
                            .toDistance(io.unitType.of(io.getSetpointDoubleInUnits() / gearRatio))
                            .in(config.kHomePosition.unit()),
                    io::applySetpoint,
                    pos -> applySetpoint(linearPositionSetpoint(pos)),
                    this::setCurrentPosition,
                    io::useSoftLimits));
  }

  @Override
  public void periodic() {
    super.periodic();
    homingHelper.ifPresent(HomingHelper::update);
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

  /** Gets the current linear position of the mechanism (accounts for gear ratio + conversion).
   * 
   * @return Current linear position of the mechanism.
   */
  public Distance getLinearPosition() {
    return converter.toDistance(getPosition());
  }

  /** Gets the current linear velocity of the mechanism (accounts for gear ratio + conversion).
   * 
   * @return Current linear velocity of the mechanism.
   */
  public LinearVelocity getLinearVelocity() {
    return converter.toLinearVelocity(getVelocity());
  }

  /** Builds a position Setpoint from a target linear Distance (accounts for gear ratio).
   * 
   * @param targetPosition Target linear position of the mechanism.
   * @return Setpoint for the target linear position.
   */
  public Setpoint linearPositionSetpoint(Distance targetPosition) {
    return Setpoint.withPositionSetpoint(converter.toAngle(targetPosition).times(gearRatio));
  }

  /** Determines whether the currently set setpoint is near the subsystem's home position.
   * 
   * @return True if setpoint is near the home position, false if not.
   */
  public boolean setpointNearHome() {
    return homingHelper.map(HomingHelper::setpointNearHome).orElse(false);
  }

  /** Determines whether the subsystem is near its homing position.
   * 
   * @return True if currently near home position, false if not.
   */
  public boolean nearHomingLocation() {
    return homingHelper.map(HomingHelper::nearHomingLocation).orElse(false);
  }

  /** Determines whether the subsystem is actively homing.
   * 
   * @return True if currently homing, false if not.
   */
  public boolean isHoming() {
    return homingHelper.map(HomingHelper::isHoming).orElse(false);
  }

  /** Determines whether the subsystem is near its active position setpoint.
   * 
   * @return True if currently near setpoint, false if not. Returns false if not in position control.
   */
  public boolean nearPositionSetpoint() {
    if (!getSetpoint().mode.isPositionControl()) {
      return false;
    }
    Distance targetDistance =
        converter.toDistance(io.unitType.of(io.getSetpointDoubleInUnits() / gearRatio));
    return nearPosition(targetDistance);
  }

  /** Determines whether the mechanism is within epsilonThreshold of a target linear position.
   * 
   * @param mechanismPosition Target linear position of the mechanism.
   * @return True if the mechanism is near the target position, false if not.
   */
  public boolean nearPosition(Distance mechanismPosition) {
    return Util.epsilonEquals(
        getLinearPosition().baseUnitMagnitude(),
        mechanismPosition.baseUnitMagnitude(),
        epsilonThreshold.baseUnitMagnitude());
  }

  /** Creates a Command that waits until the mechanism is near a target linear position.
   * 
   * @param mechanismPosition Target linear position of the mechanism.
   * @return Command that waits until the mechanism is near the target position.
   */
  public Command waitForPositionCommand(Distance mechanismPosition) {
    return Commands.waitUntil(() -> nearPosition(mechanismPosition));
  }

  /** Creates a Command that commands a linear position setpoint and waits until it arrives.
   * 
   * @param targetPosition Target linear position of the mechanism.
   * @return Command that commands the linear position setpoint and waits until it arrives.
   */
  public Command setpointCommandWithWait(Distance targetPosition) {
    return waitForPositionCommand(targetPosition)
        .deadlineFor(setpointCommand(linearPositionSetpoint(targetPosition)));
  }

  /** Enables or disables soft limits.
   * 
   * @param enable True to enable soft limits, false to disable.
   */
  public void useSoftLimits(boolean enable) {
    io.useSoftLimits(enable);
  }

  /** Sets neutral mode to brake or coast.
   * 
   * @param wantsBrake True for brake, false for coast.
   */
  public void setNeutralBrake(boolean wantsBrake) {
    io.setNeutralBrake(wantsBrake);
  }

  /** Sets the mechanism's current encoder reading to the given linear position.
   * 
   * @param position Linear position to set the current encoder reading to.
   */
  public void setCurrentPosition(Distance position) {
    io.setCurrentPosition(converter.toAngle(position).times(gearRatio));
  }
}
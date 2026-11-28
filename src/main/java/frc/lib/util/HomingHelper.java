package frc.lib.util;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.io.MotorIO.Setpoint;
import java.util.function.Consumer;
import java.util.function.Supplier;

public class HomingHelper<PosMeasure extends Measure<?>, VelMeasure extends Measure<?>> {

  public static class HomingConfig<PosMeasure extends Measure<?>, VelMeasure extends Measure<?>> {
    public PosMeasure kHomePosition;
    public Voltage kHomingVoltage;
    public Time kHomingTimeout;
    public VelMeasure kSetHomedVelocity;

    private HomingConfig() {}

    /** 
     * Creates a HomingConfig for angular mechanisms (Angle / AngularVelocity).
     * 
     * @param homePosition The position to set the mechanism to when homed.
     * @param homingVoltage The voltage to apply to the mechanism during homing.
     * @param homingTimeout The time to wait for the mechanism to home before giving up
     * @param setHomedVelocity The maximum velocity where the mechanism is considered to be homed. (i.e. stall velocity)
     * @return The created HomingConfig.
     */
    public static HomingConfig<Angle, AngularVelocity> forAngular(
        Angle homePosition,
        Voltage homingVoltage,
        Time homingTimeout,
        AngularVelocity setHomedVelocity) {
      HomingConfig<Angle, AngularVelocity> config = new HomingConfig<>();
      config.kHomePosition = homePosition;
      config.kHomingVoltage = homingVoltage;
      config.kHomingTimeout = homingTimeout;
      config.kSetHomedVelocity = setHomedVelocity;
      return config;
    }

    /**
     * Creates a HomingConfig for linear mechanisms (Distance / LinearVelocity).
     * 
     * @param homePosition The position to set the mechanism to when homed.
     * @param homingVoltage The voltage to apply to the mechanism during homing.
     * @param homingTimeout The time to wait for the mechanism to home before giving up.
     * @param setHomedVelocity The maximum velocity where the mechanism is considered to be homed. (i.e. stall velocity)
     * @return The created HomingConfig.
     */
    public static HomingConfig<Distance, LinearVelocity> forLinear(
        Distance homePosition,
        Voltage homingVoltage,
        Time homingTimeout,
        LinearVelocity setHomedVelocity) {
      HomingConfig<Distance, LinearVelocity> config = new HomingConfig<>();
      config.kHomePosition = homePosition;
      config.kHomingVoltage = homingVoltage;
      config.kHomingTimeout = homingTimeout;
      config.kSetHomedVelocity = setHomedVelocity;
      return config;
    }
  }

  private final HomingConfig<PosMeasure, VelMeasure> config;
  private final PosMeasure epsilonThreshold;
  private final Supplier<PosMeasure> positionSupplier;
  private final Supplier<VelMeasure> velocitySupplier;
  private final Supplier<Setpoint> setpointSupplier;
  private final Supplier<Double> setpointInUnitsSupplier;
  private final Consumer<Setpoint> applyVoltageConsumer;
  private final Consumer<PosMeasure> holdHomePositionConsumer;
  private final Consumer<PosMeasure> zeroPositionConsumer;
  private final Consumer<Boolean> softLimitsConsumer;

  private boolean mHoming = false;
  private boolean mNeedsToHome = true;
  private DelayedBoolean mHomingDelay;

  private HomingHelper(
      HomingConfig<PosMeasure, VelMeasure> config,
      PosMeasure epsilonThreshold,
      Supplier<PosMeasure> positionSupplier,
      Supplier<VelMeasure> velocitySupplier,
      Supplier<Setpoint> setpointSupplier,
      Supplier<Double> setpointInUnitsSupplier,
      Consumer<Setpoint> applyVoltageConsumer,
      Consumer<PosMeasure> holdHomePositionConsumer,
      Consumer<PosMeasure> zeroPositionConsumer,
      Consumer<Boolean> softLimitsConsumer) {
    this.config = config;
    this.epsilonThreshold = epsilonThreshold;
    this.positionSupplier = positionSupplier;
    this.velocitySupplier = velocitySupplier;
    this.setpointSupplier = setpointSupplier;
    this.setpointInUnitsSupplier = setpointInUnitsSupplier;
    this.applyVoltageConsumer = applyVoltageConsumer;
    this.holdHomePositionConsumer = holdHomePositionConsumer;
    this.zeroPositionConsumer = zeroPositionConsumer;
    this.softLimitsConsumer = softLimitsConsumer;
    this.mHomingDelay =
        new DelayedBoolean(Timer.getFPGATimestamp(), config.kHomingTimeout.in(Units.Seconds));
  }

  /** Creates a HomingHelper strictly for angular mechanisms (Angle / AngularVelocity). */
  public static HomingHelper<Angle, AngularVelocity> forAngular(
      HomingConfig<Angle, AngularVelocity> config,
      Angle epsilonThreshold,
      Supplier<Angle> positionSupplier,
      Supplier<AngularVelocity> velocitySupplier,
      Supplier<Setpoint> setpointSupplier,
      Supplier<Double> setpointInUnitsSupplier,
      Consumer<Setpoint> applyVoltageConsumer,
      Consumer<Angle> holdHomePositionConsumer,
      Consumer<Angle> zeroPositionConsumer,
      Consumer<Boolean> softLimitsConsumer) {
    return new HomingHelper<>(
        config,
        epsilonThreshold,
        positionSupplier,
        velocitySupplier,
        setpointSupplier,
        setpointInUnitsSupplier,
        applyVoltageConsumer,
        holdHomePositionConsumer,
        zeroPositionConsumer,
        softLimitsConsumer);
  }

  /** Creates a HomingHelper strictly for linear mechanisms (Distance / LinearVelocity). */
  public static HomingHelper<Distance, LinearVelocity> forLinear(
      HomingConfig<Distance, LinearVelocity> config,
      Distance epsilonThreshold,
      Supplier<Distance> positionSupplier,
      Supplier<LinearVelocity> velocitySupplier,
      Supplier<Setpoint> setpointSupplier,
      Supplier<Double> setpointInUnitsSupplier,
      Consumer<Setpoint> applyVoltageConsumer,
      Consumer<Distance> holdHomePositionConsumer,
      Consumer<Distance> zeroPositionConsumer,
      Consumer<Boolean> softLimitsConsumer) {
    return new HomingHelper<>(
        config,
        epsilonThreshold,
        positionSupplier,
        velocitySupplier,
        setpointSupplier,
        setpointInUnitsSupplier,
        applyVoltageConsumer,
        holdHomePositionConsumer,
        zeroPositionConsumer,
        softLimitsConsumer);
  }

  public void update() {
    if (mNeedsToHome && setpointNearHome() && nearHomingLocation()) {
      mHoming = true;
      softLimitsConsumer.accept(false);
      mHomingDelay =
          new DelayedBoolean(Timer.getFPGATimestamp(), config.kHomingTimeout.in(Units.Seconds));
    }

    if (mHoming) {
      applyVoltageConsumer.accept(Setpoint.withVoltageSetpoint(config.kHomingVoltage));

      boolean stalled =
          Math.abs(velocitySupplier.get().baseUnitMagnitude())
              < config.kSetHomedVelocity.baseUnitMagnitude();

      if (mHomingDelay.update(Timer.getFPGATimestamp(), stalled && DriverStation.isEnabled())) {
        zeroPositionConsumer.accept(config.kHomePosition);
        holdHomePositionConsumer.accept(config.kHomePosition);
        softLimitsConsumer.accept(true);
        mHoming = false;
        mNeedsToHome = false;
      }
    }
  }

  public void onSetpointApplied() {
    if (mHoming) {
      mHoming = false;
      softLimitsConsumer.accept(true);
    }
    if (!setpointNearHome()) {
      mNeedsToHome = true;
    }
  }

  @SuppressWarnings("unchecked")
  public boolean setpointNearHome() {
    Unit unit = config.kHomePosition.unit();
    return setpointSupplier.get().mode.isPositionControl()
        && Util.epsilonEquals(
            setpointInUnitsSupplier.get(),
            ((Measure<Unit>) config.kHomePosition).in(unit),
            ((Measure<Unit>) epsilonThreshold).in(unit));
  }

  @SuppressWarnings("unchecked")
  public boolean nearHomingLocation() {
    Unit unit = config.kHomePosition.unit();
    return Util.epsilonEquals(
        ((Measure<Unit>) positionSupplier.get()).in(unit),
        ((Measure<Unit>) config.kHomePosition).in(unit),
        ((Measure<Unit>) epsilonThreshold).in(unit));
  }

  public boolean isHoming() {
    return mHoming;
  }
}
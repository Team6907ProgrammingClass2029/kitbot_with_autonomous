// Copyright (c) 2026 FRC 6907, The G.O.A.T
package frc.robot.util;

import frc.robot.Constants;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Class for a tunable boolean. Gets value from dashboard in tuning mode, returns default if not or
 * value not in dashboard.
 */
public class LoggedTunableBoolean implements BooleanSupplier {
  private static final String tableKey = "/Tuning";

  private final String key;
  private boolean hasDefault = false;
  private boolean defaultValue;
  private LoggedNetworkBoolean dashboardBoolean;
  private boolean hasPendingSet = false;
  private boolean pendingSetValue = false;
  private final Map<Integer, Boolean> lastHasChangedValues = new HashMap<>();

  public LoggedTunableBoolean(String dashboardKey) {
    this.key = tableKey + "/" + dashboardKey;
  }

  public LoggedTunableBoolean(String dashboardKey, boolean defaultValue) {
    this(dashboardKey);
    initDefault(defaultValue);
  }

  public void initDefault(boolean defaultValue) {
    if (!hasDefault) {
      hasDefault = true;
      this.defaultValue = defaultValue;
      if (Constants.tuningMode) {
        dashboardBoolean = new LoggedNetworkBoolean(key, defaultValue);
      }
    }
  }

  public boolean get() {
    if (!hasDefault) {
      return false;
    }
    if (!Constants.tuningMode) {
      return defaultValue;
    }
    boolean dashboardValue = dashboardBoolean.get();
    if (hasPendingSet) {
      if (dashboardValue == pendingSetValue) {
        hasPendingSet = false;
      } else {
        return pendingSetValue;
      }
    }
    return dashboardValue;
  }

  public void set(boolean value) {
    this.defaultValue = value;
    this.hasDefault = true;
    if (Constants.tuningMode) {
      if (dashboardBoolean == null) {
        dashboardBoolean = new LoggedNetworkBoolean(key, value);
        hasPendingSet = false;
      } else {
        dashboardBoolean.set(value);
        hasPendingSet = true;
        pendingSetValue = value;
      }
    }
  }

  public boolean hasChanged(int id) {
    boolean currentValue = get();
    Boolean lastValue = lastHasChangedValues.get(id);
    if (lastValue == null || currentValue != lastValue) {
      lastHasChangedValues.put(id, currentValue);
      return true;
    }
    return false;
  }

  @Override
  public boolean getAsBoolean() {
    return get();
  }
}

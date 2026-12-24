namespace AdvancedFlightComputer.Features.AutoStage;

// Type marker for the AUTOSTAGE gauge button.
// GaugeButtonFlightComputer resolves it by Type.Name with the first hit, so the name is distinct from the standalone AutoStage mod's marker and the two buttons cannot bind to each other's type.
// The button is bound to Enabled, which toggles. A press sends Arm or Disarm instead, because under Signal Delay the switch can change before the press arrives.
public enum AfcAutoStageToggle { Enabled, Arm, Disarm }

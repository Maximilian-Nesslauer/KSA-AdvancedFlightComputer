using System;
using System.Collections.Generic;
using System.Globalization;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.LaunchTower;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console.Pages;

/// <summary>
/// TOWER: the launch tower nearest the craft on screen, or the one picked from the towers within
/// <see cref="RangeM"/>. Its state, the presets of its declaration, STOP, one row per actuator that sets its command
/// in the units the declaration shows (displayBase + value), and SEAT TOWER. Commands act at once through the limiter
/// and the interlocks, so the page commits nothing. The page's subject is a tower, not the controlled craft.
/// </summary>
internal static class TowerPage
{
    /// <summary>How far from the craft on screen a tower is listed, m.</summary>
    internal const double RangeM = 20_000.0;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static readonly List<(TowerHandle Tower, double DistanceM)> _near = new();
    private static readonly Dictionary<string, double> _typed = new(StringComparer.Ordinal);
    private static WeakReference<Part>? _picked;

    internal static void ResetSelection()
    {
        _picked = null;
        _typed.Clear();
    }

    public static CommitSpec Draw(in PageContext ctx)
    {
        if (!TowerRegistry.Any)
        {
            ConsoleUi.MutedWrapped("NO ENABLED MOD DECLARES A LAUNCH TOWER.");
            return CommitSpec.None;
        }
        if (!SharedVehicleHooks.LaunchTowerEnabled)
        {
            ConsoleUi.WarningWrapped("TOWER HOOKS OFF: POSES NOT RESTORED.");
            ConsoleUi.MutedWrapped("The launch tower patches did not load (the log says why), so a tower stands in its rest pose and cannot be moved.");
            return CommitSpec.None;
        }

        foreach (TowerHandle refused in LaunchTowers.Loaded)
        {
            if (!refused.State.Bound)
                ConsoleUi.WarningWrapped($"TOWER {refused.Spec.Name} ON '{refused.Vehicle.Id}' IS LEFT AS LOADED: {refused.State.Refused.ToUpperInvariant()}.");
        }

        LaunchTowers.Near(ctx.Frame.Subject, RangeM, _near);
        if (_near.Count == 0)
        {
            ConsoleUi.MutedWrapped($"NO LAUNCH TOWER WITHIN {RangeM / 1000.0:0} KM.");
            return CommitSpec.None;
        }

        TowerHandle t = Pick();
        TowerState s = t.State;
        TowerSpec spec = t.Spec;

        ConsoleUi.Readout("STATE".AsSpan(), StateText(t).AsSpan());
        if (TowerActuators.HeldByWarp && s.Busy)
            ConsoleUi.Warning("HELD: TIME WARP. THE MOVES GO ON AT 1X.".AsSpan());
        else if (s.NearContact)
            ConsoleUi.Muted("SLOW: A CRAFT IS NEAR THE TOWER.".AsSpan());
        if (TowerSeat.OtherTowerAtPad(t) is TowerHandle other)
            ConsoleUi.WarningWrapped($"ANOTHER TOWER AT THIS PAD: '{other.Vehicle.Id}'.");
        if (GuardOutAtPad(t) is string guardOut)
            ConsoleUi.WarningWrapped(guardOut);

        if (spec.Presets.Length > 0)
        {
            var names = new string[spec.Presets.Length];
            int active = -1;
            PresetSpec? commanded = LaunchTowers.CommandedPreset(t);
            for (int i = 0; i < names.Length; i++)
            {
                names[i] = spec.Presets[i].Name;
                if (ReferenceEquals(spec.Presets[i], commanded))
                    active = i;
            }
            int picked = ConsoleUi.ChoiceRow("PRESET", "AfcTowerPreset", names, active,
                description: "", labelTip: "Sets the commands the declaration names for that preset. The interlocks order the moves.");
            if (picked >= 0 && picked != active)
                LaunchTowers.ApplyPreset(t, names[picked]);
        }
        if (ConsoleUi.ButtonRow("MOTION", "STOP", "AfcTowerStop", "Every actuator stops where it is, and a tracker loses the tower."))
            LaunchTowers.Stop(t);

        for (int i = 0; i < spec.Actuators.Length; i++)
            ActuatorRow(t, i);

        SeatRow(t);
        return CommitSpec.None;
    }

    private static TowerHandle Pick()
    {
        int index = 0;
        Part? wanted = null;
        _picked?.TryGetTarget(out wanted);
        for (int i = 0; i < _near.Count; i++)
        {
            if (ReferenceEquals(_near[i].Tower.Part, wanted))
                index = i;
        }
        if (_near.Count > 1)
        {
            int shown = Math.Min(_near.Count, 4);
            var labels = new string[shown];
            for (int i = 0; i < shown; i++)
            {
                double d = _near[i].DistanceM;
                labels[i] = _near[i].Tower.Spec.Name + (double.IsFinite(d) && d > 0.0 ? " " + Fmt.Distance(d) : "");
            }
            int picked = ConsoleUi.ChoiceRow("TOWER", "AfcTowerPick", labels, Math.Min(index, shown - 1),
                labelTip: "The towers near the craft on screen, nearest first.");
            if (picked >= 0)
                index = picked;
        }
        TowerHandle t = _near[index].Tower;
        _picked = new WeakReference<Part>(t.Part);
        return t;
    }

    private static string StateText(TowerHandle t)
    {
        TowerState s = t.State;
        string motion = s.Motion.Moving ? "MOVING" : s.Busy ? (s.Held ? "HELD" : "WAITING") : "SETTLED";
        Situation where = t.Vehicle.Situation;
        string ground = !where.HasTerrainContact() ? "NOT ON THE GROUND" : where.IsOnRails() ? "LANDED, ASLEEP" : "LANDED, AWAKE";
        string owner = s.Owner switch
        {
            TowerOwner.Tracker => "TRACKER",
            TowerOwner.Preset => "PRESET",
            _ => "MANUAL",
        };
        return $"{motion}, {ground}. {owner}";
    }

    // The command row of one actuator, in the units the declaration shows, then a line while it moves or waits.
    private static void ActuatorRow(TowerHandle t, int index)
    {
        TowerState s = t.State;
        ActuatorSpec a = t.Spec.Actuators[index];
        bool degrees = a.Kind == ActuatorKind.Hinge;
        string unit = a.Unit.Length > 0 ? a.Unit : degrees ? "deg" : "m";
        string id = "##AfcTower" + a.Name;
        double shown = a.Display(s.Motion.Command[index]);
        string tip = string.Format(Inv, "The target of {0}, from {1:0.#} to {2:0.#} {3}. Up to {4:0.#} {3}/s; slower while a craft is near the tower.",
            a.Label, a.Display(a.Min), a.Display(a.Max), unit, a.Rate);
        if (ValueRow(a.Label, id, ref shown, degrees ? 1.0 : 0.5, unit, tip))
            LaunchTowers.Command(t, index, shown - a.DisplayBase, TowerOwner.Manual);

        int waiting = s.Motion.WaitingFor[index];
        if (waiting >= 0)
            ConsoleUi.Warning(string.Format(Inv, "{0} WAITS FOR {1} AT {2:0.#} {3}.", a.Label, t.Spec.Actuators[waiting].Label, a.Display(s.Motion.Current[index]), unit).AsSpan());
        else if (s.Motion.Current[index] != s.Motion.Command[index])
            ConsoleUi.Muted(string.Format(Inv, "{0} NOW {1:0.#} {2}.", a.Label, a.Display(s.Motion.Current[index]), unit).AsSpan());
    }

    // An InputDouble that commands only when the edit is done, so typing 135 does not send the arm to 1 and then 13 first.
    private static bool ValueRow(string label, string id, ref double value, double step, string unit, string tip)
    {
        float room = ConsoleUi.UnitRoom(unit);
        ConsoleUi.BeginRow(label.AsSpan(), ConsoleUi.StepFieldWidth + room);
        ConsoleUi.RowFieldUnit(ConsoleUi.StepFieldWidth, unit);
        double edited = value;
        if (ImGui.InputDouble(id, ref edited, step, step * 10.0, "%.1f", ImGuiInputTextFlags.CharsDecimal))
            _typed[id] = edited;
        bool done = false;
        if (!ImGui.IsItemActive() && _typed.Remove(id, out double typed))
        {
            value = typed;
            done = true;
        }
        if (tip.Length > 0 && ConsoleWidgets.RowHovered)
            ConsoleUi.Card(label, tip);
        ConsoleUi.EndRow();
        return done;
    }

    private static void SeatRow(TowerHandle t)
    {
        SeatCheck check = TowerSeat.Check(t);
        if (check.Can && check.OffsetM <= TowerSeat.SeatedM)
        {
            ConsoleUi.Readout("PAD".AsSpan(), ("SEATED ON " + check.Pad.ToUpperInvariant()).AsSpan());
            return;
        }
        if (check.Can)
        {
            string tip = string.Format(Inv, "Moves the tower so its booster axis stands on {0}, {1:0.0} m from where it is now. Only while no other craft is within {2:0} m of the pad.",
                check.Pad, check.OffsetM, TowerSeat.PadClearM);
            if (ConsoleUi.ButtonRow("PAD", "SEAT TOWER", "AfcTowerSeat", tip))
                TowerSeat.Request(t);
            return;
        }
        ConsoleUi.MutedWrapped("SEAT TOWER: " + check.Why + ".");
    }

    // While a stack stands at the pad, a guard that is not clear (the QD arm out) must be cleared before ignition.
    private static string? GuardOutAtPad(TowerHandle t)
    {
        foreach (InterlockSpec rule in t.Spec.Interlocks)
        {
            if (rule.GuardClear(t.State.Motion.Current[rule.Guard]))
                continue;
            if (TowerSeat.CraftAtPad(t) is null)
                return null;
            return t.Spec.Actuators[rule.Guard].Label + " OUT: RETRACT BEFORE IGNITION.";
        }
        return null;
    }
}

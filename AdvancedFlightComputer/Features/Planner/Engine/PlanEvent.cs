using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Serialization;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What changes the path of the craft at a body.</summary>
public enum Means { Gravity, Engine, Air }

/// <summary>What an event leads to: the start of the plan, a pass on to the next body, an orbit, the ground, or a craft in orbit. A new one goes at the end, because flights are kept by these numbers.</summary>
public enum Outcome { Start, PassOn, Orbit, Ground, Craft }

/// <summary>How the craft goes on from the planet it arrives at to a moon: from the orbit asked for, from an orbit whose apoapsis the solver picks, straight from the arrival, or the cheaper of the last two.</summary>
public enum MoonPath { Set, Orbit, Direct, Best }

public enum LiftOff { Now, Time, Best }

public enum LightLimit { Off, Prefer, Require }

public enum PlanAim { LeastDv, LeastTime }

/// <summary>One event of a plan: a body, what the craft does there by which means, and the limits. Altitudes in km, angles in deg, spans in days or hours as named, times in days on the clock of the plan.</summary>
public sealed record PlanEvent
{
    public required string Body { get; init; }
    public required Means Means { get; init; }
    public required Outcome Then { get; init; }
    /// <summary>Drag passes lower the orbit to <see cref="FinalAp"/> after the capture.</summary>
    public bool Lowers { get; init; }

    /// <summary>What the event asks of each quantity in <see cref="LimitOn"/>. The properties below that read it are short ways to one bound.</summary>
    public LimitSet Limits { get; init; } = LimitSet.None;

    /// <summary>The time asked for, or null for the solver to pick.</summary>
    [JsonIgnore]
    public double? Hold
    {
        get => Limits[LimitOn.Time] is { IsSet: true } at ? at.Least : null;
        init => Limits = value is { } t ? Limits.With(LimitOn.Time, Bound.At(t)) : Hold != null ? Limits.With(LimitOn.Time, null) : Limits;
    }

    /// <summary>The latest time while none is asked for.</summary>
    [JsonIgnore]
    public double? NoLaterThan
    {
        get => Hold == null ? Limits[LimitOn.Time]?.Most : null;
        init => Limits = Hold == null ? Limits.With(LimitOn.Time, new Bound(Limits[LimitOn.Time]?.Least, value)) : Limits;
    }

    public double Pe { get; init; }
    public double Ap { get; init; }
    /// <summary>The one inclination asked for.</summary>
    [JsonIgnore]
    public double? Inc
    {
        get => Limits[LimitOn.Inc] is { IsSet: true } at ? at.Least : null;
        init => Limits = Limits.With(LimitOn.Inc, value is { } inc ? Bound.At(inc) : null);
    }

    /// <summary>The least time to stay, days.</summary>
    [JsonIgnore]
    public double Stay
    {
        get => Limits[LimitOn.Stay]?.Least ?? 0.0;
        init => Limits = Limits.With(LimitOn.Stay, new Bound(value, Limits[LimitOn.Stay] is { Most: { } most } ? Math.Max(most, value) : null));
    }

    /// <summary>The planner put this event in to make the plan flyable.</summary>
    public bool Auto { get; init; }

    /// <summary>A flyby until a moon next to it needed an orbit here.</summary>
    public bool WasFlyby { get; init; }

    /// <summary>The most full turns on the way to this event, or null for the usual: none about the star, and a few about a planet.</summary>
    public int? MostTurns { get; init; }

    // Departure
    public int Passes { get; init; } = 1;
    public bool FromSite { get; init; }
    public LiftOff LiftOff { get; init; } = LiftOff.Best;
    public double? LiftOffAt { get; init; }
    /// <summary>The orbit the craft is in, in the common frame. Null when the plan picks the plane of a parking orbit.</summary>
    public HeldOrbit? Parked { get; init; }
    public double AzMin { get; init; }
    public double AzMax { get; init; } = 180.0;

    // Flyby
    /// <summary>The lowest periapsis of the pass.</summary>
    [JsonIgnore]
    public double MinAlt
    {
        get => Limits[LimitOn.Pe]?.Least ?? 0.0;
        init => Limits = Limits.With(LimitOn.Pe, new Bound(value, Limits[LimitOn.Pe] is { Most: { } most } ? Math.Max(most, value) : null));
    }

    /// <summary>Counts at the arrival at a planet with a moon next (see <see cref="PlanEdit.PicksMoonPath"/>).</summary>
    public MoonPath Moon { get; init; }
    /// <summary>The periapsis to raise to before a transfer to a moon, or null for the solver to pick.</summary>
    [JsonIgnore]
    public double? TourPe
    {
        get => Limits[LimitOn.TourPe]?.Least;
        init => Limits = Limits.With(LimitOn.TourPe, value is { } pe ? Bound.At(pe) : null);
    }

    // Aerobrake
    public double Dip { get; init; }
    public double FinalAp { get; init; }
    public int BrakePasses { get; init; } = 120;

    // Landing, and the launch site of the departure
    public string Site { get; init; } = "";
    /// <summary>The name of the site under a craft on the ground, wherever it stands.</summary>
    public const string CraftSite = "CURRENT POSITION";
    public double Lat { get; init; }
    public double Lon { get; init; }
    /// <summary>Hours after capture in which the orbit passes over the site.</summary>
    public double PassMin { get; init; } = 6.0;
    public double PassMax { get; init; } = 72.0;
    /// <summary>The craft in the air. With it the entry angle comes from <see cref="EntryWindow"/>, unless <see cref="SetAngles"/> is on.</summary>
    public EntryCraft? Ship { get; init; }
    /// <summary>The entry angles are the two below, whatever the craft bears.</summary>
    public bool SetAngles { get; init; }
    public double Fpa { get; init; } = 12.0;
    public double FpaMax { get; init; } = 14.0;
    public double EntryVMax { get; init; } = 12.0;
    public LightLimit Light { get; init; } = LightLimit.Prefer;
    public double LstFrom { get; init; } = 10.0;
    public double LstTo { get; init; } = 14.0;
    public double SunElMin { get; init; } = 10.0;
    public double LightDv { get; init; } = 200.0;

    // Rendezvous
    public string Craft { get; init; } = "";
    /// <summary>Hours after capture in which the rendezvous happens.</summary>
    public double RdvMax { get; init; } = 72.0;
    /// <summary>The option picked, as hours after capture, or null for the cheapest.</summary>
    public double? RdvWanted { get; init; }

    public bool Stops => Then != Outcome.PassOn;

    /// <summary>Lands from a capture orbit, not straight from the arrival.</summary>
    public bool FromOrbit => Then == Outcome.Ground && Means != Means.Air;

    /// <summary>The craft can go on from here: it holds an orbit.</summary>
    public bool InOrbit => Then is not Outcome.PassOn and not Outcome.Ground;

    /// <summary>The craft comes to its orbit through the air: it arrives in it, and lifts its periapsis out of it at the end.</summary>
    public bool Dips => Then == Outcome.Orbit && (Lowers || Means == Means.Air);

    /// <summary>The craft can fly in the air of the body, where it has some.</summary>
    public bool MeetsAir => Then == Outcome.Ground || Lowers || Means == Means.Air;

    /// <summary>The solver has a price for this kind of event.</summary>
    public bool Modelled => (Means, Then, Lowers) is (Means.Gravity, Outcome.PassOn, false) or (Means.Engine, Outcome.Start or Outcome.Craft, false) or (Means.Engine, Outcome.Orbit, _) or (Means.Air, Outcome.Orbit, _) or (Means.Air, Outcome.PassOn, false)
        or (Means.Engine or Means.Air, Outcome.Ground, false);
}

/// <summary>What an event is, apart from how it is done.</summary>
public enum EventKind { Flyby, Orbit, Land, Rendezvous, Entry, Exit }

/// <summary>Where a moon goes when the plan already has an orbit about its planet.</summary>
public enum MoonPlace { Before, After, Instead }

/// <summary>The forms of event with defaults of their own. Each is a means, an outcome and defaults, which <see cref="PlanEdit.Make"/> puts together.</summary>
public enum GoalChoice { Flyby, Capture, Aerobrake, LandDirect, CaptureToLand, Rendezvous }

/// <summary>The events of a mission and the search limits.</summary>
public sealed record MissionPlan
{
    public required IReadOnlyList<PlanEvent> Events { get; init; }
    /// <summary>The earliest departure and the days after it to search. The usual ones hold a whole turn of Mars past the Earth, 780 days.</summary>
    public double Earliest { get; init; }
    public double Window { get; init; } = 900.0;
    public PlanAim Aim { get; init; }
    /// <summary>The craft whose flight this plan belongs to, as it is flown or with changes, or empty. It says nothing to the solver, so it is not in <see cref="Key"/>.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public string? Flight { get; init; }
    /// <summary>The rest of a plan in flight. On a long orbit its next departure can come after the window, which only says how far to search.</summary>
    [JsonIgnore]
    public bool UnderWay { get; init; }

    public int Last => Events.Count - 1;

    public MissionPlan With(int index, PlanEvent now)
    {
        PlanEvent[] events = Events.ToArray();
        events[index] = now;
        return this with { Events = events };
    }

    public MissionPlan With(IEnumerable<PlanEvent> events) => this with { Events = events.ToArray() };

    /// <summary>A text that is equal for equal inputs of the solver.</summary>
    public string Key() => string.Join("|", Events) + "|" + Earliest.ToString("R") + "|" + Window.ToString("R") + "|" + Aim + (UnderWay ? "|UNDER WAY" : "");
}

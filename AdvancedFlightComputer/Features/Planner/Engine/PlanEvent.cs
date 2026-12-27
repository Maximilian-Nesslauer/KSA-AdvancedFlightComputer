using System;
using System.Collections.Generic;
using System.Linq;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What the craft does at an event. A new one goes at the end, because plans are kept by these names.</summary>
public enum PlanGoal { Depart, Flyby, Capture, Aerobrake, Land, Rendezvous }

/// <summary>How the craft goes on from the planet it arrives at to a moon: from the orbit asked for, from an orbit whose apoapsis the solver picks, straight from the arrival, or the cheaper of the last two.</summary>
public enum MoonPath { Set, Orbit, Direct, Best }

public enum LiftOff { Now, Time, Best }

public enum LightLimit { Off, Prefer, Require }

public enum PlanAim { LeastDv, LeastTime }

/// <summary>One event of a plan: a body, a goal and its limits. Altitudes in km, angles in deg, spans in days or hours as named, times in days on the clock of the plan.</summary>
public sealed record PlanEvent
{
    public required string Body { get; init; }
    public required PlanGoal Goal { get; init; }

    /// <summary>The time asked for, or null for the solver to pick.</summary>
    public double? Hold { get; init; }
    public double? NoLaterThan { get; init; }
    public double Pe { get; init; }
    public double Ap { get; init; }
    public double? Inc { get; init; }
    public double Stay { get; init; }
    /// <summary>The planner put this event in to make the plan flyable.</summary>
    public bool Auto { get; init; }

    // Departure
    public int Passes { get; init; } = 1;
    public bool FromSite { get; init; }
    public LiftOff LiftOff { get; init; } = LiftOff.Best;
    public double? LiftOffAt { get; init; }
    public double AzMin { get; init; }
    public double AzMax { get; init; } = 180.0;

    // Flyby
    public double MinAlt { get; init; }

    /// <summary>Counts at the arrival at a planet with a moon next (see <see cref="PlanEdit.PicksMoonPath"/>).</summary>
    public MoonPath Moon { get; init; }
    /// <summary>The periapsis to raise to before a transfer to a moon, or null for the solver to pick.</summary>
    public double? TourPe { get; init; }

    // Aerobrake
    /// <summary>The air takes the craft from its arrival to the capture apoapsis, not the engine.</summary>
    public bool ByAir { get; init; }
    public double Dip { get; init; }
    public double FinalAp { get; init; }
    public int BrakePasses { get; init; } = 120;

    // Landing, and the launch site of the departure
    public string Site { get; init; } = "";
    public double Lat { get; init; }
    public double Lon { get; init; }
    /// <summary>Lands from a capture orbit, not straight from the arrival.</summary>
    public bool FromOrbit { get; init; }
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

    public bool Stops => Goal is not PlanGoal.Flyby;

    /// <summary>The craft can go on from here: it holds an orbit.</summary>
    public bool InOrbit => Goal is not PlanGoal.Flyby and not PlanGoal.Land;
}

/// <summary>The goals a body offers. LAND comes as two choices, straight in and through a capture orbit.</summary>
public enum GoalChoice { Flyby, Capture, Aerobrake, LandDirect, CaptureToLand, Rendezvous }

/// <summary>The events of a mission and the search limits.</summary>
public sealed record MissionPlan
{
    public required IReadOnlyList<PlanEvent> Events { get; init; }
    /// <summary>The earliest departure and the days after it to search.</summary>
    public double Earliest { get; init; }
    public double Window { get; init; } = 500.0;
    public PlanAim Aim { get; init; }

    public int Last => Events.Count - 1;

    public MissionPlan With(int index, PlanEvent now)
    {
        PlanEvent[] events = Events.ToArray();
        events[index] = now;
        return this with { Events = events };
    }

    public MissionPlan With(IEnumerable<PlanEvent> events) => this with { Events = events.ToArray() };

    /// <summary>A text that is equal for equal inputs of the solver.</summary>
    public string Key() => string.Join("|", Events) + "|" + Earliest.ToString("R") + "|" + Window.ToString("R") + "|" + Aim;
}

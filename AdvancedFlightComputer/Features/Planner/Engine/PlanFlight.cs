using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Serialization;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>Where a craft is: km and km/s about a body, or about the star when the name is empty, in the common frame, at a time in days.</summary>
public readonly record struct CraftState(string Centre, V3 R, V3 V, double T);

/// <summary>A coast of a plan that is flown. Names and numbers only, so it can be kept with a save.</summary>
public sealed record FlownLeg
{
    public string From { get; init; } = "";
    public string To { get; init; } = "";
    /// <summary>The body the coast is about, or empty for the star.</summary>
    public string Centre { get; init; } = "";
    public double Depart { get; init; }
    public double Arrive { get; init; }
    /// <summary>The burn on the way: its time, or null without one, its place about the centre, and its change of velocity.</summary>
    public double? BurnAt { get; init; }
    public V3 BurnPlace { get; init; }
    public V3 BurnChange { get; init; }
    /// <summary>The correction before that burn, or instead of it, when the leg was solved again in flight: its time, or null without one or once it has flown, and its change of velocity.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public double? FixAt { get; init; }
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public V3 FixChange { get; init; }
    /// <summary>The velocity against the body left, or zero from an orbit about the centre.</summary>
    public V3 Leaving { get; init; }
    /// <summary>The most full turns about the centre on the way, and the pole that the transfer goes round. +Z when it is zero.</summary>
    public int Turns { get; init; }
    public V3 Pole { get; init; }
    /// <summary>The orbits that the plan waits in before a pass that has to keep its date, and the velocity it leaves them with. Null in other legs and in older saves.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public IReadOnlyList<PlanLead>? Lead { get; init; }
    public V3 Going { get; init; }
    /// <summary>The velocity against the body of a pass that has to keep its date, or zero.</summary>
    public V3 Arriving { get; init; }
}

/// <summary>What the plan on a page is to the craft of the page.</summary>
public enum PlanShown
{
    /// <summary>The craft flies no plan, and this one is nobody's.</summary>
    NotFlown,
    /// <summary>The one the craft flies.</summary>
    Flown,
    /// <summary>The one the craft flies, with edits that it does not fly.</summary>
    Changed,
    /// <summary>The craft flies another one.</summary>
    Other,
    /// <summary>Another craft flies it.</summary>
    OtherCraft,
}

/// <summary>A place on the ground of a body, deg.</summary>
public readonly record struct GroundSite(double Lat, double Lon);

/// <summary>What the craft aims at and does at a body of a plan that is flown. Radii in km, the normal in the common frame.</summary>
public sealed record FlownStop
{
    public string Body { get; init; } = "";
    public Outcome Then { get; init; }
    /// <summary>What saves had in the place of <see cref="Then"/>: a number for DEPART, FLYBY, CAPTURE, AEROBRAKE, LAND or RENDEZVOUS. It is only read.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public int? Goal
    {
        get => null;
        init => Then = value switch { 1 => Outcome.PassOn, 2 or 3 => Outcome.Orbit, 4 => Outcome.Ground, 5 => Outcome.Craft, null => Then, _ => Outcome.Start };
    }
    public double T { get; init; }
    public double Pe { get; init; }
    /// <summary>The apoapsis after the capture burn, or 0 for no capture.</summary>
    public double Ap { get; init; }
    public V3 Normal { get; init; }
    /// <summary>The planned burn at the periapsis of a flyby, m/s.</summary>
    public double FlybyDv { get; init; }
    /// <summary>An arrival straight into the air.</summary>
    public bool Entry { get; init; }
    /// <summary>The air takes the speed off, not the engine: the exit apoapsis, km, or 0.</summary>
    public double AirAp { get; init; }
    /// <summary>The craft goes on from a pass through the air with this velocity far from the body, km/s, or zero.</summary>
    public V3 AirOut { get; init; }
    /// <summary>The next thing at this body is a pass through the air.</summary>
    [JsonIgnore]
    public bool ByAir => AirAp > 0.0 || AirOut.Length > 0.0;
    /// <summary>The craft in the air, for the error an entry can bear.</summary>
    public EntryCraft? Ship { get; init; }
    /// <summary>The orbit after drag passes, as a radius, and the lowest radius of the passes, km. 0 without passes.</summary>
    public double FinalAp { get; init; }
    public double Dip { get; init; }
    /// <summary>A pass that has to keep its date, because the leg after it burns on its way or goes to another body about the same centre.</summary>
    public bool Dated { get; init; }
    /// <summary>The periapsis to lift to at once after the first pass, as a radius, or 0 while drag passes follow it.</summary>
    public double RaiseTo { get; init; }
    /// <summary>The apoapsis after the capture can move to make the moon after it stand right.</summary>
    public bool FreeAp { get; init; }
    /// <summary>The moon the craft goes past this body to, or empty. The arrival has to keep its time then.</summary>
    public string Through { get; init; } = "";
    /// <summary>The velocity far from this body, when the craft goes from its moon straight to the star. There is no other aim here then. Zero otherwise.</summary>
    public V3 Away { get; init; }
    /// <summary>At the pass of a moon on the way out of its planet: that velocity of the stop after it. Only the search for a burn sets it.</summary>
    [JsonIgnore]
    internal V3 Beyond { get; init; }
    /// <summary>What the plan has for the departure from here, m/s, or 0.</summary>
    public double LeaveDv { get; init; }
    /// <summary>What the plan has for the capture burn here, m/s, or 0.</summary>
    public double CaptureDv { get; init; }
    /// <summary>The place of a landing, deg, or null.</summary>
    public GroundSite? Site { get; init; }
}

/// <summary>What solving the rest of a plan again changed: the delta-v still to burn, m/s, or null when the plan before had no way on, the date of the last event, days, and when it was done.</summary>
public sealed record PlanChange(double? Dv, double Days, double T);

/// <summary>A solved plan as the craft flies it: the legs and stops with their aims, and how far the craft is.</summary>
public sealed record PlanFlight
{
    public string Craft { get; init; } = "";
    public IReadOnlyList<FlownLeg> Legs { get; init; } = Array.Empty<FlownLeg>();
    /// <summary>One more than the legs. The first is the departure.</summary>
    public IReadOnlyList<FlownStop> Stops { get; init; } = Array.Empty<FlownStop>();
    /// <summary>The leg the craft flies or leaves for next.</summary>
    public int Leg { get; init; }
    /// <summary>The events and limits it was made from, and their solution. Null in a flight from an older save.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public MissionPlan? Plan { get; init; }
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public KeptSolution? Solved { get; init; }
    /// <summary>The orbit about the star that a craft left when it is the start itself. It is on another one after that.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public PlanEllipse? Left { get; init; }

    /// <summary>A burn of it has flown since the rest was last solved, so it may be cheaper another way now (see <see cref="PlanAgain"/>).</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public bool Due { get; init; }
    /// <summary>What the last solve of the rest changed, up to the next burn. Null when it changed nothing.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public PlanChange? Changed { get; init; }

    /// <summary>The bodies for the page of this flight: the craft as a start stays where it left.</summary>
    public PlanSystem Seen(PlanSystem system)
        => Left is not { } orbit ? system : new PlanSystem(system.Star, system.Mu, system.All.Where(b => b.Name != Craft).Append(PlanBody.Point(Craft, null, orbit)));

    /// <summary>The same flight after a craft got another name: the one that flies it, or one that it meets.</summary>
    public PlanFlight Renamed(string from, string to)
    {
        string Own(string name) => name == from ? to : name;
        return this with
        {
            Craft = Own(Craft), Legs = Legs.Select(l => l with { From = Own(l.From), To = Own(l.To) }).ToArray(), Stops = Stops.Select(s => s with { Body = Own(s.Body) }).ToArray(),
            Plan = Plan == null ? null : Renamed(Plan, from, to), Solved = Solved?.Renamed(from, to),
        };
    }

    /// <summary>The plan is the one of this flight. After the departure its window says nothing any more.</summary>
    public bool Flies(MissionPlan plan, bool departed)
        => Plan is { } own && own.Aim == plan.Aim && (departed || (own.Earliest == plan.Earliest && own.Window == plan.Window)) && (ReferenceEquals(own.Events, plan.Events) || own.Events.SequenceEqual(plan.Events));

    /// <param name="own">The flight that the plan is marked with, or null.</param>
    /// <param name="departed">That flight has left its start.</param>
    /// <param name="holds">The craft of the page flies a plan.</param>
    public static PlanShown Shown(MissionPlan plan, PlanFlight? own, bool departed, string craft, bool holds)
        => own != null && own.Flies(plan, departed) ? own.Craft == craft ? PlanShown.Flown : PlanShown.OtherCraft
            : own != null && own.Craft == craft ? PlanShown.Changed : holds ? PlanShown.Other : PlanShown.NotFlown;

    public static MissionPlan Renamed(MissionPlan plan, string from, string to)
        => plan with { Flight = plan.Flight == from ? to : plan.Flight, Events = plan.Events.Select(e => e.Body == from || e.Craft == from ? e with { Body = e.Body == from ? to : e.Body, Craft = e.Craft == from ? to : e.Craft } : e).ToArray() };

    public static PlanFlight Of(PlanSystem system, PlanSolution s, string craft)
    {
        MissionPlan plan = s.Plan;
        var legs = new List<FlownLeg>();
        var stops = new List<FlownStop> { new() { Body = plan.Events[0].Body, Then = Outcome.Start, T = s.Stops[0].T, LeaveDv = s.Stops[0].Dv } };
        for (int i = 1; i < plan.Events.Count; i++)
        {
            PlanLeg leg = s.Legs[i - 1];
            legs.Add(new FlownLeg
            {
                From = Leaves(system, system[plan.Events[i - 1].Body], leg.Centre).Name, To = plan.Events[i].Body, Centre = leg.Centre?.Name ?? "", Depart = leg.Depart, Arrive = leg.Arrive,
                BurnAt = leg.Burn?.T, BurnPlace = leg.Burn?.Position ?? V3.Zero, BurnChange = leg.Burn?.Change ?? V3.Zero, FixAt = leg.Trim?.T, FixChange = leg.Trim?.Change ?? V3.Zero, Leaving = leg.Leaving ?? V3.Zero,
                Turns = Math.Abs(leg.Turns), Pole = leg.Centre is { } c ? PlanTour.Pole(c, system[plan.Events[i - 1].Body], system[plan.Events[i].Body]) : V3.Zero,
            });
            stops.Add(Stop(system[plan.Events[i].Body], plan.Events[i], s.Stops[i], leg, i < plan.Last ? s.Legs[i] : null, i < plan.Last ? plan.Events[i + 1].Body : "") with { T = leg.Arrive, Dated = i < plan.Last && plan.Events[i].Then == Outcome.PassOn && !s.Stops[i].Direct && leg.Centre != null && s.Legs[i].Centre == leg.Centre && (s.Legs[i].Burn != null || system[plan.Events[i + 1].Body] != leg.Centre) });
            // The aim through the pass takes out a small burn at a moon between two moons, and leaves no work for minutes beside it.
            if (stops[^1].Dated && stops[^1].FlybyDv < PlanThrough.SmallDv && plan.Events[i + 1].Body is var on && system[on] != leg.Centre && !system[on].Craft)
                stops[^1] = stops[^1] with { FlybyDv = 0.0 };
            if (stops[^1].Dated || leg.Burn != null && leg.Lead.Count > 0)
                legs[^1] = legs[^1] with { Arriving = leg.Arriving ?? V3.Zero };
            if ((stops[^1].Dated || leg.Burn != null && leg.Lead.Count > 0) && legs[^1].From == legs[^1].Centre)
                legs[^1] = legs[^1] with { Lead = leg.Lead, Going = leg.Velocity };
            stops[^1] = Inside(system[plan.Events[i].Body], stops[^1]) with { LeaveDv = s.Stops[i].DepartDv ?? 0.0, Site = plan.Events[i].Then == Outcome.Ground ? new GroundSite(plan.Events[i].Lat, plan.Events[i].Lon) : null };
            if (stops[^1].Ap > 0.0 && stops[^1].Then != Outcome.PassOn)
                stops[^1] = stops[^1] with { CaptureDv = s.Stops[i].Capture() };
        }
        return new PlanFlight { Craft = craft, Legs = legs, Stops = stops, Plan = plan, Solved = new KeptSolution(system, s), Left = system[plan.Events[0].Body] is { Craft: true, Parent: null } own && own.Name == craft ? own.Orbit : null };
    }

    // The body that a leg leaves: one about its centre, so a craft at a moon stands for its moon.
    private static PlanBody Leaves(PlanSystem system, PlanBody from, PlanBody? centre)
    {
        while (from != centre && from.Parent is { } parent && parent != centre)
            from = parent;
        return from;
    }

    // The sphere of a very small moon ends lower than the orbits a plan asks for.
    private static FlownStop Inside(PlanBody b, FlownStop s)
    {
        if (b.Craft || !(b.Sphere > b.Radius))
            return s;
        double pe = Math.Min(s.Pe, 0.5 * (b.Radius + b.Sphere));
        return s with { Pe = pe, Ap = s.Ap > 0.0 ? Math.Max(pe, Math.Min(s.Ap, 0.95 * b.Sphere)) : 0.0 };
    }

    private static FlownStop Stop(PlanBody b, PlanEvent e, PlanStop s, PlanLeg into, PlanLeg? away, string next)
    {
        var stop = new FlownStop { Body = b.Name, Then = e.Then, Ship = e.Ship };
        // A return from a moon arrives on an orbit about the centre itself.
        V3 v = into.Arriving ?? V3.Zero;
        V3 back = into.Normal != V3.Zero ? into.Normal : into.To.Length > 0.0 && into.Velocity.Length > 0.0 ? V3.Cross(into.From, into.Velocity).Unit() : V3.Zero;
        V3 Plane() => v.Length > 0.0 ? b.FromBody(PlanLimits.Plane(b.ToBody(v), e).Normal) : back;
        if (b.Craft)
            return stop;
        if (s.Direct && into.Centre == b)
            return stop with { Then = Outcome.PassOn, Normal = into.Normal, Away = away?.Leaving ?? V3.Zero };
        if (s.Direct && away != null)
        {
            V3 h = V3.Cross(away.From, away.Velocity);
            double ec = (V3.Cross(away.Velocity, h) * (1.0 / b.Mu) - away.From.Unit()).Length;
            return stop with { Then = Outcome.PassOn, Pe = V3.Dot(h, h) / b.Mu / (1.0 + ec), Normal = h.Unit(), Through = next };
        }
        // The apoapsis of a capture before a moon is free, and that of another orbit is not.
        bool free = s.Orbit is { Round: false } && away?.Centre == b && into.Centre != b;
        e = s.Flown(e);
        switch (e.Then)
        {
            case Outcome.PassOn when s.Air != V3.Zero:
                return stop with { Pe = s.PeRadius, Normal = b.FromBody(s.PassNormal), AirOut = s.Air };
            case Outcome.PassOn:
                V3 turn = away?.Leaving is { } on ? V3.Cross(v, on) : V3.Zero;
                return stop with { Pe = Math.Max(s.PeRadius, b.Radius + e.MinAlt), Normal = s.PassNormal != V3.Zero ? b.FromBody(s.PassNormal) : turn.Length > 1e-9 * v.Length * v.Length ? turn.Unit() : Plane(), FlybyDv = s.Dv };
            case Outcome.Craft when s.Meet is { } m:
                return stop with { Pe = m.Radius, Ap = Math.Max(m.ApRadius, m.Radius), Normal = m.FromMoon ? m.Normal : b.FromBody(m.Normal) };
            case Outcome.Ground when s.Land is { Orbit: { } o }:
                return stop with { Pe = b.Radius + o.Pe, Ap = b.Radius + o.Ap, Normal = b.FromBody(o.Pass.Normal) };
            case Outcome.Ground when s.Land is { Arc: { } arc }:
                return stop with { Pe = arc.P / (1.0 + arc.E), Normal = b.FromBody(arc.W) * Math.Sign(V3.Dot(b.FromBody(arc.W), back) is var side && side != 0.0 ? side : 1.0), Entry = true };
            case Outcome.Ground when s.Land is { Site: { } site }:
                V3 vb = b.ToBody(v);
                EntryConic c = PlanCosts.Entry(b, v.Length, site.Fpa);
                return stop with { Pe = c.P / (1.0 + c.E), Normal = b.FromBody(V3.Cross(-vb.Unit(), site.P).Unit()), Entry = b.EntryAlt > 0.0 };
            case Outcome.Orbit when v.Length > 0.0 && Aerocapture.Of(b, e, v.Length) is { } air:
                return stop with { Pe = b.Radius + air.Pe, AirAp = b.Radius + e.Ap, Normal = s.Orbit is { HasPlane: true } o2 ? o2.Normal : Plane(), Dip = b.Radius + e.Dip, FinalAp = b.Radius + e.FinalAp, RaiseTo = e.Lowers ? 0.0 : b.Radius + e.Pe, FreeAp = free };
            case Outcome.Orbit when e.Dips:
                return stop with { Pe = b.Radius + e.Dip, Ap = b.Radius + e.Ap, Normal = s.Orbit is { HasPlane: true } a ? a.Normal : Plane(), Dip = b.Radius + e.Dip, FinalAp = b.Radius + e.FinalAp, RaiseTo = e.Lowers ? 0.0 : b.Radius + e.Pe };
            default:
                double pe = s.Orbit?.Pe ?? e.Pe, ap = s.Orbit?.Ap ?? e.Ap;
                return stop with { Pe = b.Radius + pe, Ap = b.Radius + Math.Max(pe, ap), Normal = s.Orbit is { HasPlane: true } held ? held.Normal : Plane(), FreeAp = free };
        }
    }

    /// <summary>The stop a departure leaves from. In orbit at a stop the flight is still on the leg to it.</summary>
    public int LeavesFrom(NextBurn burn) => Stops[Leg + 1].Body == burn.Target ? Leg : Leg + 1;

    /// <summary>The same flight once this burn has flown: another transfer has another arrival, and what is left can be cheaper another way.</summary>
    public PlanFlight With(NextBurn burn)
    {
        PlanFlight after = Moved(burn);
        if ((burn.Kind is NextKind.Correction or NextKind.Departure) && Leg < Legs.Count && Legs[Leg] is var on && burn.Centre == on.Centre)
        {
            // It is not offered a second time.
            FlownLeg[] legs = after.Legs.ToArray();
            legs[Leg] = legs[Leg] with { FixAt = null, FixChange = V3.Zero, Depart = burn.Kind == NextKind.Departure && on.From == Craft ? Math.Min(legs[Leg].Depart, burn.T) : legs[Leg].Depart };
            after = after with { Legs = legs };
        }
        return after with { Due = true, Changed = null };
    }

    private PlanFlight Moved(NextBurn burn)
    {
        FlownLeg[] legs = Legs.ToArray();
        if (burn.KeepsDates)
            return this;
        // The steps from a long orbit are another way than the one with the planned burn.
        if (burn.Kind == NextKind.Phasing && Array.FindIndex(legs, Leg, l => l.To == burn.Target && l.Centre == burn.Centre) is >= 0 and var next && legs[next].BurnAt is { } at)
        {
            legs[next] = legs[next] with { Depart = Math.Max(legs[next].Depart, at), BurnAt = null, BurnPlace = V3.Zero, BurnChange = V3.Zero };
            return this with { Legs = legs };
        }
        if (double.IsNaN(burn.Arrives))
        {
            // After a stop the plan's own departure can go days off its date. The craft is on the next leg from then on.
            if (burn.Kind != NextKind.Departure || Leg + 1 >= legs.Length || legs[Leg].To != burn.Centre || legs[Leg + 1] is not { } away || away.Centre != burn.Centre || away.To != burn.Target)
                return this;
            legs[Leg + 1] = away with { Depart = burn.T };
            return this with { Legs = legs };
        }
        FlownStop[] stops = Stops.ToArray();
        // In orbit at a stop the flight is still on the leg to it, and the burn is for the one after.
        int on = Array.FindIndex(legs, Leg, l => l.To == burn.Target && l.Centre == burn.Centre) is >= 0 and var own ? own : Leg;
        legs[on] = legs[on] with { Depart = burn.T, Arrive = burn.Arrives, BurnAt = null, BurnPlace = V3.Zero, BurnChange = V3.Zero, Turns = 0 };
        stops[on + 1] = stops[on + 1] with { T = burn.Arrives };
        return this with { Legs = legs, Stops = stops };
    }

    /// <summary>The same flight with <see cref="Leg"/> moved on to where the craft is now. It never moves back.</summary>
    public PlanFlight At(PlanSystem system, in CraftState now)
    {
        PlanFlight f = this;
        while (f.Leg < f.Legs.Count - 1)
        {
            FlownLeg leg = f.Legs[f.Leg], next = f.Legs[f.Leg + 1];
            FlownStop stop = f.Stops[f.Leg + 1];
            bool left = now.Centre == next.Centre && now.Centre != leg.Centre && now.Centre != leg.To;
            // From one body to the next about the same centre: the date of the stop is over, and the craft moves away from the body.
            if (now.Centre == next.Centre && now.Centre == leg.Centre && leg.To != leg.Centre && now.T > leg.Arrive - (leg.Turns > 0 ? 0.1 : 0.5) * (leg.Arrive - leg.Depart) && system.Find(leg.To) is { } b)
            {
                (V3 r, V3 v) = b.Orbit.At(now.T);
                left |= V3.Dot(now.R - r, now.V - v) > 0.0 && (now.T > stop.T || (now.R - r).Length < (now.T > leg.Arrive - 0.1 * (leg.Arrive - leg.Depart) ? 3.0 : 1.2) * b.Sphere);
            }
            // About the planet of the next moon: the way straight on, or an orbit that meets the moon after the burn for it. Before that burn it is chance, at any speed.
            left |= now.Centre == leg.To && now.Centre == next.Centre && now.Centre != leg.Centre && (stop.Then == Outcome.PassOn || (!stop.FreeAp || now.T > next.Depart - 1e-3) && PlanNext.Meets(system, next, now));
            left |= now.Centre == next.Centre && system.Find(leg.To) is { } met && PlanNext.Beside(met, now);
            if (!left)
                break;
            f = f with { Leg = f.Leg + 1 };
        }
        return f;
    }
}

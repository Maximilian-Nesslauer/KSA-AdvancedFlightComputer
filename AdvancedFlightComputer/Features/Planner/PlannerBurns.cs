using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.Transfer;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Planner;

/// <summary>
/// Makes the burns of a mission plan, one at a time: each is worked out from where the craft is, after the one before it has flown. The first burn made holds the plan for the craft, with the save, so later
/// edits on the page do not move what the craft flies. The game is read on the main thread, and a worker finds the burn.
/// </summary>
internal static class PlannerBurns
{
    private const double DayS = PlannerFrame.DayS;
    internal const string FileName = "afc-mission-plan.json";
    /// <summary>The plan on the page, which no craft has to fly.</summary>
    internal const string PageFileName = "afc-mission-page.json";
    /// <summary>The burns created and not flown yet, with their places.</summary>
    internal const string BurnsFileName = "afc-mission-burns.json";

    // The time to turn to the burn and to look at it, s, and how old an answer gets before it is worked out again, ms.
    private const double PrepareS = 600.0;
    private const long FreshMs = 20000, LeastMs = 1000;
    // An orbit that has changed by more than these shares gives another burn.
    private const double OrbitShare = 2e-6;

    private sealed record Work(PlanFlight Flight, CraftState From, CraftLimits Limits, CancellationTokenSource Stop, Task<(PlanFlight Flight, NextBurn Burn)> Run);

    private static readonly Dictionary<string, PlanFlight> _held = new(StringComparer.Ordinal);
    private static Work? _work;
    private static Work? _done;
    private static long _doneMs;
    private static (PlanSolution? Of, string Craft, PlanFlight? Flight) _candidate, _compared;
    private static string _craft = "";

    /// <summary>A burn as created: its place and its change of velocity, common frame, with the values last given to it.</summary>
    private sealed record Node(Burn Burn, string Centre, double3 Place, double3 Change, UniverseTime Time, double3 DvVlf)
    {
        /// <summary>What the plan has it for, or null after a load of an older save. The plan moves on only when it has flown.</summary>
        public NextBurn? Made { get; init; }
        /// <summary>The coast before it.</summary>
        public CraftState? Before { get; init; }
        /// <summary>The coast that the craft has stayed on since then, on the clock of the game. While that changes, an engine runs.</summary>
        public (CraftState Coast, UniverseTime Since)? Still { get; init; }
        /// <summary>It is in the flight plan a frame after it was made. Once it was there, it is gone when it is not.</summary>
        public bool Seen { get; init; }
        public bool Started { get; init; }
        /// <summary>The player changed it or let its time go by, so it is only watched.</summary>
        public bool Loose { get; init; }
    }

    private static readonly Dictionary<string, Node> _nodes = new(StringComparer.Ordinal);
    /// <summary>A <see cref="Node"/> in a save. The burn is one of the flight plan of the craft, which the game keeps.</summary>
    /// <param name="Kind">What the plan has it for, with those after it. Null in an older save, where the plan has moved on with the burn already.</param>
    private sealed record SavedNode(string Centre, V3 Place, V3 Change, double TimeS, V3 DvVlf, NextKind? Kind = null, string Target = "", double T = 0.0, double? Arrives = null, bool KeepsDates = false);

    // Those of the save that have not found their burn again, and how often it was looked for.
    private static readonly Dictionary<string, (SavedNode Node, int Looked)> _lost = new(StringComparer.Ordinal);
    private static long _nodesMs;

    /// <summary>The next burn of the craft on the page, or null while there is no answer.</summary>
    public static NextBurn? Next { get; private set; }
    /// <summary>The plan that burn belongs to, with the leg the craft is on.</summary>
    public static PlanFlight? Flight { get; private set; }
    /// <summary>The expected cutoff error of that burn, m/s.</summary>
    public static double CutoffMs { get; private set; }

    public static bool Holds(Vehicle? craft) => craft != null && _held.ContainsKey(craft.Id);

    /// <summary>The flight of a craft, or null.</summary>
    public static PlanFlight? Held(string? craft) => craft != null ? _held.GetValueOrDefault(craft) : null;

    /// <summary>What the plan on the page is to a craft.</summary>
    public static PlanShown Shown(Vehicle? craft)
    {
        if (PlannerSession.Plan is not { } plan)
            return PlanShown.NotFlown;
        PlanShown shown = PlanFlight.Shown(plan, Held(plan.Flight), plan.Flight is { } own && Departed(own), craft?.Id ?? "", Holds(craft));
        // A flight of an older save has only its stops to go by.
        return shown == PlanShown.Other && Held(craft!.Id)!.Plan == null && PlannerSession.Solved && Matches(craft, PlannerSession.Solution!) ? PlanShown.Flown : shown;
    }

    /// <summary>A craft with a plan has left the place where that starts.</summary>
    public static bool Departed(string craft)
    {
        if (Held(craft) is not { } held)
            return false;
        if (held.Leg > 0 || PlannerSession.System is not { } system || Find(craft) is not { } vehicle)
            return held.Leg > 0;
        return State(vehicle) is not { } now || PlanRest.Departed(system, held, now);
    }

    private static Vehicle? Find(string id)
    {
        if (Universe.CurrentSystem is not { } game)
            return null;
        foreach (Astronomical body in game.All.AsSpan())
            if (body is Vehicle { IsDisposed: false } craft && craft.Id == id)
                return craft;
        return null;
    }

    // The solution shown has the stops of the plan the craft holds. Its dates may have moved in flight.
    private static bool Matches(Vehicle craft, PlanSolution s)
    {
        if (!_held.TryGetValue(craft.Id, out PlanFlight? held))
            return false;
        if (!ReferenceEquals(_compared.Of, s) || _compared.Craft != craft.Id)
            _compared = (s, craft.Id, PlanFlight.Of(PlannerSession.System!, s, craft.Id));
        return _compared.Flight is { } f && f.Stops.Count == held.Stops.Count && Math.Abs(f.Stops[0].LeaveDv - held.Stops[0].LeaveDv) < 0.5
            // The plan of a craft that left long ago, solved again, is another mission.
            && Math.Abs(f.Stops[0].T - held.Stops[0].T) < 1.0 && f.Stops.Zip(held.Stops).All(x => x.First.Normal.Length == 0.0 || x.Second.Normal.Length == 0.0 || V3.Dot(x.First.Normal.Unit(), x.Second.Normal.Unit()) > 0.9998)
            && f.Stops.Zip(held.Stops).All(x => x.First.Body == x.Second.Body && x.First.Then == x.Second.Then && x.First.Site == x.Second.Site && x.First.Ship == x.Second.Ship && Math.Abs(x.First.Pe - x.Second.Pe) < 1.0 && Math.Abs(x.First.Ap - x.Second.Ap) < 1.0);
    }

    /// <summary>What the craft still has to burn of the plan it holds, m/s, by the numbers of the solution it was made from.</summary>
    public static double Left(Vehicle craft, PlanSolution s)
    {
        PlanFlight held = _held[craft.Id];
        double now = PlannerFrame.Now, sum = 0.0;
        // In orbit at a stop the flight is still on the leg to it, so what happened there is flown.
        bool there = Next is { } next && (next.Why == "PLAN COMPLETE" || (next.Ready && next.Target != held.Stops[held.Leg + 1].Body));
        if (there)
            return Rest(held.Leg + 1) + (Next!.Ready ? Math.Max(Next.Dv, Next.Kind == NextKind.Phasing ? held.Stops[held.Leg + 1].LeaveDv : 0.0) : 0.0);
        double Rest(int leg) => Enumerable.Range(leg + 1, Math.Max(0, s.Stops.Count - leg - 1)).Sum(i => s.Stops[i].Dv) + Enumerable.Range(leg, Math.Max(0, held.Legs.Count - leg)).Sum(i => s.Legs[i].Burn?.Dv ?? 0.0);
        for (int i = held.Leg + 1; i < s.Stops.Count; i++)
            sum += s.Stops[i].Dv;
        for (int i = held.Leg; i < held.Legs.Count; i++)
            sum += held.Legs[i].BurnAt is { } at && at > now ? s.Legs[i].Burn?.Dv ?? 0.0 : 0.0;
        if (held.Legs[held.Leg].FixAt is { } fix && fix > now && Next is not { Kind: NextKind.Correction })
            sum += s.Legs[held.Leg].Trim?.Dv ?? 0.0;
        return sum + (Next is { Kind: NextKind.Departure or NextKind.Correction or NextKind.Phasing } burn ? burn.Dv : 0.0);
    }

    /// <summary>The body the craft is on its way to with the plan it holds, or empty.</summary>
    public static string OnTheWay(Vehicle? craft, PlanSystem system)
    {
        if (craft == null || !_held.TryGetValue(craft.Id, out PlanFlight? held) || State(craft) is not { } now)
            return "";
        held = held.At(system, now);
        FlownLeg leg = held.Legs[held.Leg];
        // On the way out of the sphere of the body left, or on a coast that gets there.
        bool leaves = now.Centre != leg.Centre && now.Centre != leg.To && system.Find(now.Centre) is { } b && PlanNext.Shape(now.R, now.V, b.Mu).E >= 1.0;
        return leaves || PlanNext.Meets(system, leg, now) ? leg.To : "";
    }

    /// <summary>How many events of the plan on the page the craft has behind it.</summary>
    public static int Behind(Vehicle? craft) => Shown(craft) is PlanShown.Flown or PlanShown.Changed || Held(craft?.Id) is { Plan: null } ? Held(craft!.Id)!.Leg : 0;

    /// <summary>The plan leaves from an orbit in another plane than the craft is in, as after a change to another craft.</summary>
    public static bool OtherOrbit(Vehicle? craft) => craft != null && PlannerSession.StartsAtCraft && PlannerSession.Plan is { Last: > 0 } plan && plan.Events[0].Parked is { } from && State(craft) is { } now
        && V3.Dot(V3.Cross(now.R, now.V).Unit(), from.Normal.Unit()) < 0.9998;

    /// <summary>The held plan does not go on well from where the craft is.</summary>
    public static bool InTrouble => Next is { } next && (next.Ready
        ? Ui.Logic.PlannerText.Missed(next.Dv, next.PlannedDv) || (next.Kind == NextKind.Correction && !(next.PlannedDv > 0.0) && next.Dv > Ui.Logic.PlannerText.LargeCorrection)
        : next.Why.StartsWith("OFF COURSE", StringComparison.Ordinal) || next.Why.StartsWith("PLAN LEAVES FROM", StringComparison.Ordinal) || next.Why.StartsWith("CRAFT IS NOT ON THE WAY", StringComparison.Ordinal) || next.Why.StartsWith("PERIAPSIS HAS PASSED", StringComparison.Ordinal));

    /// <summary>Why a craft that holds a plan can't fly the one on the page instead, or empty.</summary>
    public static string TakeRefusal(Vehicle craft)
    {
        if (CourseCorrector.BurnPlanned(craft))
            return Ui.Logic.PlannerText.DeleteBurn;
        if (PlannerSession.Plan is not { Last: > 0 } plan)
            return "NO DESTINATION";
        if (PlannerSession.Running || PlannerSession.Solution is not { } s)
            return "SOLVING";
        if (!s.Ok)
            return "NO SOLUTION";
        if (PlannerSession.Refining)
            return Ui.Logic.PlannerText.Refining;
        if (!s.Holds)
            return Ui.Logic.PlannerText.NoBurns;
        if (Shown(craft) == PlanShown.Changed && Departed(craft.Id))
            return PlannerSession.Rest == null ? "SOLVING" : "";
        if (OnTheWay(craft, PlannerSession.System!) is { Length: > 0 } to)
            return "ON THE WAY TO " + to.ToUpperInvariant() + ".";
        if (!PlannerSession.StartsAtCraft)
            return Ui.Logic.PlannerText.StartsElsewhere(plan.Events[0].Body, PlannerFrame.PlaceOf(craft));
        return plan.Events[0].FromSite ? "PLAN STARTS ON THE GROUND." : OtherOrbit(craft) ? Ui.Logic.PlannerText.OtherOrbit : Candidate(craft) == null ? "NO SOLUTION" : "";
    }

    /// <summary>The plan on the page as a flight, when it is solved inside its limits and starts at the craft in its orbit.</summary>
    private static PlanFlight? Candidate(Vehicle craft)
    {
        if (!PlannerSession.Solved || PlannerSession.Solution is not { } s || s.Plan.Last == 0 || !PlannerSession.StartsAtCraft || s.Plan.Events[0].FromSite || OtherOrbit(craft) || Shown(craft) == PlanShown.OtherCraft)
            return null;
        if (!ReferenceEquals(_candidate.Of, s) || _candidate.Craft != craft.Id)
            _candidate = (s, craft.Id, s.Holds ? PlanFlight.Of(PlannerSession.System!, s, craft.Id) : null);
        return _candidate.Flight;
    }

    /// <summary>The burn made here is in the flight plan of the craft, and stands there until it is flown or deleted.</summary>
    public static bool Created(Vehicle? craft) => Made(craft) != null;

    private static Node? Made(Vehicle? craft) => craft != null && _nodes.TryGetValue(craft.Id, out Node? node) && !node.Loose && craft.FlightComputer.BurnPlan.TryGetBurn(node.Burn) ? node : null;

    // The search looks for a burn there is still time for, so it would show the one a turn later.
    private static NextBurn AsMade(NextBurn burn, Node node) => burn with { T = node.Burn.Time.Seconds() / DayS, Change = Vector(node.Change) * 1e-3 };

    private static (string Craft, CraftBurn? Burn, long Ms) _drawn = ("", null, 0);

    /// <summary>The burn that leaves a stop of the plan on the page, as this craft makes it: the one in its flight plan, or else the one <see cref="Next"/> would create. Null while there is none. The same object until the burn changes.</summary>
    public static CraftBurn? Drawn(Vehicle? craft)
    {
        const long EveryMs = 250;
        if (craft is not { IsDisposed: false } || _craft != craft.Id || PlannerSession.System is not { } system || Flight is not { } flight || Next is not { Ready: true, Kind: NextKind.Departure or NextKind.Phasing } next
            || Shown(craft) is not (PlanShown.Flown or PlanShown.NotFlown))
        {
            _drawn = ("", null, 0);
            return null;
        }
        bool same = _drawn.Craft == craft.Id, burning = craft.FlightComputer.Burn is { StartedAt: not null } target
            && CraftBurn.Runs(target.IgnitionTime.Seconds(), target.ImpulsiveInstant.Seconds(), Universe.GetElapsedTime().Seconds());
        if (same && !burning && Environment.TickCount64 - _drawn.Ms < EveryMs)
            return _drawn.Burn;
        // From the ignition on, the orbit of the craft has a part of the burn in it, so the picture stays as it was until the search gives the burn after this one.
        if (same && _drawn.Burn is { } last && (burning || (last.T <= PlannerFrame.Now && Math.Abs(next.T - last.T) < 1.0 / DayS)))
            return last;
        CraftBurn? found = _done is { } done ? CraftBurn.Of(system, flight, next, done.From) : null, burn = burning ? found : Planned(craft, flight, next, found) ?? found;
        _drawn = (craft.Id, same && burn != null && burn.Like(_drawn.Burn) ? _drawn.Burn : burn, Environment.TickCount64);
        return _drawn.Burn;
    }

    // The burn made here, or else the first one in the flight plan when it is about the one found, with the state at cutoff that the game has worked out.
    private static CraftBurn? Planned(Vehicle craft, PlanFlight flight, NextBurn next, CraftBurn? found)
    {
        Burn? own = Made(craft)?.Burn;
        if ((own ?? craft.FlightComputer.BurnPlan.FindFirstExecutableBurn()) is not { } burn || !(burn.Time > Universe.GetElapsedTime()) || craft.Orbit is not { Parent: { } parent } orbit || (parent is IOrbiter ? parent.Id : "") != next.Centre)
            return null;
        doubleQuat common = parent.GetCci2Cce();
        V3 Km(double3 cci) => Vector(cci.Transform(common)) * 1e-3;
        var at = orbit.GetStateVectorsAt(burn.Time);
        (V3 R, V3 V)? cut = null;
        // A burn that ends in another sphere of influence is in the frame of that one.
        if (burn.FlightPlan is { } plan && FiniteBurns.LastBurnPiece(plan)?.BurnTrajectory is { } flown && flown.NextParent == null)
            cut = (Km(flown.PositionCci), Km(flown.VelocityCci));
        var planned = new CraftBurn(next.Centre, flight.LeavesFrom(next), burn.Time.Seconds() / DayS, Km(at.PositionCci), Km(at.VelocityCci), Km(FiniteBurns.VlfToCci(orbit, burn.Time, burn.DeltaVVlf)), next.Kind == NextKind.Phasing, cut);
        // The player can have a burn for something else first.
        return own != null || (found != null && found.Near(planned)) ? planned : null;
    }

    /// <summary>Takes a finished burn and starts the next search. Called by the page each frame it draws.</summary>
    public static void Poll(Vehicle? craft)
    {
        if (craft is not { IsDisposed: false } || PlannerSession.System is not { } system || (_held.GetValueOrDefault(craft.Id) ?? Candidate(craft)) is not { } flight || State(craft) is not { } now)
        {
            Clear();
            // On the ground there is no coast to read.
            if (craft is { IsDisposed: false } && craft.Situation.HasAnyContact() && _held.GetValueOrDefault(craft.Id) is { } flown && flown.Stops[^1].Then == Outcome.Ground && craft.Orbit?.Parent is IOrbiter ground && ground.Id == flown.Stops[^1].Body)
                Next = NextBurn.No("LANDED. PLAN COMPLETE", ground.Id);
            return;
        }
        if (_craft != craft.Id)
            Clear();
        _craft = craft.Id;
        Node? made = Made(craft);
        if (made != null && Next is { Ready: true } shown)
        {
            _work?.Stop.Cancel();
            Next = AsMade(shown, made);
            return;
        }
        if (_work is { Run.IsCompleted: true } ended)
        {
            _work = null;
            if (ended.Run.IsCompletedSuccessfully && ReferenceEquals(ended.Flight, flight))
            {
                (PlanFlight at, Next) = ended.Run.Result;
                // Only the leg comes from the search. The rest of the flight can have changed since it began.
                Flight = at.Leg == flight.Leg ? flight : flight with { Leg = at.Leg };
                CutoffMs = ended.Limits.CutoffMs + 1000.0 * ended.Limits.ShareError * Next.Change.Length;
                (_done, _doneMs) = (ended, Environment.TickCount64);
                // The leg only moves on, and a held plan remembers it.
                if (_held.ContainsKey(craft.Id) && Flight.Leg != flight.Leg)
                {
                    Swap(flight, flight = Flight);
                }
            }
            else if (ended.Run.IsFaulted)
            {
                Next = NextBurn.No("NO BURN FOUND. SEE LOG.");
                (_done, _doneMs) = (ended, Environment.TickCount64);
                LogHelper.WarnOnce("planner:burn", $"[AFC] The next burn of the mission plan could not be worked out: {ended.Run.Exception}");
            }
            ended.Stop.Dispose();
        }
        if (_work is { } running)
        {
            if (!ReferenceEquals(running.Flight, flight))
                running.Stop.Cancel();
            return;
        }
        CraftLimits limits = Limits(craft);
        if (_done is { } done && ReferenceEquals(done.Flight, flight) && !Stale(system, done, now, limits))
            return;
        if (_done is { } other && !ReferenceEquals(other.Flight, flight))
            Next = null;
        var stop = new CancellationTokenSource();
        CancellationToken token = stop.Token;
        _work = new Work(flight, now, limits, stop, Task.Run(() =>
        {
            PlanFlight at = flight.At(system, now);
            return (at, PlanNext.Find(flight.Seen(system), at, now, limits, token));
        }, token));
    }

    private static bool Stale(PlanSystem system, Work done, in CraftState now, in CraftLimits limits)
    {
        long age = Environment.TickCount64 - _doneMs;
        if (age < LeastMs)
            return false;
        if (age > FreshMs || done.From.Centre != now.Centre || Math.Abs(limits.LeadDays - done.Limits.LeadDays) > 0.5 * done.Limits.LeadDays || (Next is { Ready: true } burn && burn.T < now.T + 0.5 * limits.LeadDays))
            return true;
        // Under warp a second is days. A wait that is over, a burn that has passed or an answer a day old is worked out again.
        if (now.T - done.From.T > 1.0 || Next is { Ready: false } wait && wait.Until <= now.T || Next is { Ready: true } past && past.T <= now.T)
            return true;
        double mu = now.Centre.Length == 0 ? system.Mu : system.Find(now.Centre)?.Mu ?? 0.0;
        if (!(mu > 0.0))
            return false;
        // The momentum and the energy stay on a coast.
        return Turned(mu, done.From, now);
    }

    /// <summary>Two states that are not on one coast.</summary>
    internal static bool Turned(double mu, in CraftState from, in CraftState now)
    {
        V3 h0 = V3.Cross(from.R, from.V), h1 = V3.Cross(now.R, now.V);
        static double Energy(in CraftState s, double m) => 0.5 * V3.Dot(s.V, s.V) - m / s.R.Length;
        double e0 = Energy(from, mu), scale = mu / Math.Min(from.R.Length, now.R.Length);
        return (h1 - h0).Length > OrbitShare * h0.Length || Math.Abs(Energy(now, mu) - e0) > OrbitShare * scale;
    }

    /// <summary>Puts a flight in the place of the one a craft holds. The answer on the page stays.</summary>
    internal static void Swap(PlanFlight old, PlanFlight now)
    {
        _held[now.Craft] = now;
        if (_done is { } done && ReferenceEquals(done.Flight, old))
            _done = done with { Flight = now };
        if (_work is { } work && ReferenceEquals(work.Flight, old))
            _work = work with { Flight = now };
        if (ReferenceEquals(Flight, old))
            Flight = now;
    }

    /// <summary>The craft on its coast, or null on the ground.</summary>
    public static CraftState? State(Vehicle craft)
    {
        if (craft.Orbit is not { Parent: { } parent } orbit || craft.Situation.HasAnyContact())
            return null;
        doubleQuat toCommon = parent.GetCci2Cce();
        var state = orbit.GetStateVectorsAt(Universe.GetElapsedTime());
        return new CraftState(parent is IOrbiter ? parent.Id : "", Vector(state.PositionCci.Transform(toCommon)) * 1e-3, Vector(state.VelocityCci.Transform(toCommon)) * 1e-3, PlannerFrame.Now);
    }

    /// <summary>What a burn of the craft gets wrong. The engines stop on a frame, so a strong engine ends further off, and the pointing error grows with the burn.</summary>
    public static CraftLimits Limits(Vehicle craft)
    {
        const double LeastMs = 0.1, FrameS = 0.02, Share = 0.003;
        ReadOnlySpan<FiniteBurnPhase> phases = FiniteBurns.FullThrottlePhases(craft);
        double accel = FiniteBurns.HasThrust(phases) && craft.TotalMass > 0.0 ? phases[0].Thrust / craft.TotalMass : 0.0;
        double half = accel > 0.0 && Next is { Ready: true } burn ? 0.5 * burn.Dv / accel : 0.0;
        return new CraftLimits(LeastMs + FrameS * accel, Share, (PrepareS + half) / DayS);
    }

    private static (PlanSolution? Of, int Engines, double Mass, (double Seconds, double Dv)? Burn) _long;

    /// <summary>The length of the departure burn of this craft, s, and what it adds to the plan, m/s. Null when the plan does not leave from the craft in its orbit, or has left.</summary>
    public static (double Seconds, double Dv)? LongDeparture(Vehicle? craft, PlanSolution s)
    {
        if (craft is not { IsDisposed: false } || !PlannerSession.StartsAtCraft || OtherOrbit(craft) || (PlannerSession.Plan!.Flight is { } flown && Departed(flown)) || PlannerSession.System is not { } system)
            return null;
        int engines = FiniteBurns.PhaseSignature(craft);
        double mass = craft.TotalMass;
        if (!ReferenceEquals(_long.Of, s) || _long.Engines != engines || Math.Abs(mass - _long.Mass) > 1e-3 * mass)
        {
            var phases = new List<Thrusting>();
            foreach (FiniteBurnPhase phase in FiniteBurns.FullThrottlePhases(craft))
                phases.Add(new Thrusting(phase.Thrust, phase.MassFlowRate, phase.MaxSeconds));
            _long = (s, engines, mass, PlanBurnTime.Departure(system, s, phases, mass));
        }
        return _long.Burn;
    }

    #region Create

    /// <summary>Why the burn on the page can't be made now, or empty.</summary>
    public static string Refusal(Vehicle craft)
    {
        if (Next is not { Ready: true } burn)
            return Next == null ? "WORKING OUT BURN" : Next.Why;
        if (!Holds(craft) && PlannerSession.Refining)
            return Ui.Logic.PlannerText.Refining;
        if (CourseCorrector.BurnPlanned(craft))
            return "A BURN IS ALREADY PLANNED";
        if (burn.T <= PlannerFrame.Now)
            return "WORKING OUT BURN";
        // Nothing else compares a plan from a free orbit with the one the craft is in. About the star and on the way out of a sphere there is no ORBIT to set.
        if (!Holds(craft) && burn.Kind == NextKind.Departure && PlannerSession.Plan?.Events[0].Parked == null && Ui.Logic.PlannerText.Missed(burn.Dv, burn.PlannedDv)
            && PlannerSession.System is { } system && PlannerFrame.Start(system, craft).Parked != null)
            return Ui.Logic.PlannerText.FreeOrbit;
        if (PatchAt(craft, burn) == null)
            return "BURN NOT ON TRAJECTORY";
        return CommsGate.PlanRefusal(craft);
    }

    private static PatchedConic? PatchAt(Vehicle craft, NextBurn burn)
        => craft.FlightPlan.TryFindPatch(new UniverseTime(burn.T * DayS)) is { } patch && patch.Orbit?.Parent is { } parent && (parent is IOrbiter ? parent.Id : "") == burn.Centre ? patch : null;

    /// <summary>Hands the pass through air that is next to AEROPASS on LAND: the way out or the apoapsis to come out with, and the plane. False when the next step is no such pass.</summary>
    public static bool SetAeroPass(Vehicle craft, NextBurn pass)
    {
        static double3 Game(V3 v) => new(v.X, v.Y, v.Z);
        if (pass.AirPassOut.Length > 0.0)
            GuidanceWindow.SetAeroPass(craft, 0.0, Game(pass.AirPassNormal), Game(pass.AirPassOut) * 1000.0);
        else if (pass.AirPassAp > 0.0 && PlannerSession.System?.Find(pass.Target) is { } body)
            GuidanceWindow.SetAeroPass(craft, pass.AirPassAp - body.Radius, Game(pass.AirPassNormal), default);
        else
            return false;
        return true;
    }

    /// <summary>Adds the burn on the page to the flight plan of the craft and holds the plan for it.</summary>
    public static void Create(Vehicle craft)
    {
        if (Refusal(craft).Length > 0 || Next is not { } next || Flight is not { } flight || PatchAt(craft, next) is not { } patch)
            return;
        var time = new UniverseTime(next.T * DayS);
        doubleQuat toParent = patch.Orbit.Parent.GetCci2Cce().Inverse();
        // The burn belongs to a place in the orbit. Over hundreds of turns before a departure the craft can be elsewhere at that time, because its orbit is no longer quite the one the search read.
        if (_done is { } from && from.From.Centre == next.Centre && patch.Orbit.Eccentricity < 1.0 && PlannerSession.System?.Find(next.Centre) is { } centre)
        {
            V3 planned = PlanMath.Coast(from.From.R, from.From.V, next.T - from.From.T, centre.Mu).R;
            (UniverseTime over, double off) = AtPlace(patch.Orbit, new double3(planned.X, planned.Y, planned.Z).Transform(toParent), time);
            if (Math.Abs(off) > PlaceOff)
            {
                DefaultCategory.Log.Info($"[AFC] Mission plan of {craft.Id}: at the time of the burn the craft is {off / PlanMath.Deg:F2} deg off its place, so the burn moves by {(over - time).Seconds():F1} s.");
                time = over > Universe.GetElapsedTime() ? over : over + new UniverseTime(patch.Orbit.Period);
            }
        }
        var state = patch.Orbit.GetStateVectorsAt(time);
        double3 change = new double3(next.Change.X, next.Change.Y, next.Change.Z) * 1000.0;
        double3 dvVlf = change.Transform(toParent).Transform(state.GetVlf2ParentCci().OrIdentity().Inverse());
        FiniteBurnGoal goal = next.Kind switch
        {
            NextKind.Capture or NextKind.PassTrim or NextKind.PassRaise or NextKind.Trim when !next.Late => FiniteBurnGoal.Apsis,
            NextKind.Departure or NextKind.Flyby => FiniteBurnGoal.Transfer(null),
            _ => FiniteBurnGoal.SameOrbit,
        };
        (UniverseTime at, double3 refined) = FiniteBurns.Refine(patch.Orbit, time, dvVlf, FiniteBurns.FullThrottlePhases(craft), goal);
        Burn burn = Burn.Create(patch.Orbit.GetPointAt(at), at.Seconds(), refined, patch, craft);
        burn.IsGizmoActive = false;
        InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = burn, FlightComputer = craft.FlightComputer, AddBurn = true });
        var there = patch.Orbit.GetStateVectorsAt(at);
        doubleQuat common = patch.Orbit.Parent.GetCci2Cce();
        _nodes[craft.Id] = new Node(burn, next.Centre, there.PositionCci.Transform(common).NormalizeOrZero(), refined.Transform(there.GetVlf2ParentCci().OrIdentity()).Transform(common), at, refined) { Made = next, Before = State(craft) };
        // The first burn makes the plan on the page the one of the craft.
        if (!Holds(craft) && flight.Plan is { } plan)
        {
            flight = flight with { Plan = plan with { Flight = craft.Id } };
            PlannerSession.Mark(flight.Plan);
        }
        _held[craft.Id] = flight;
        // The same flight object, so the answer on the page stays.
        if (_done is { } done)
            _done = done with { Flight = flight };
        DefaultCategory.Log.Info($"[AFC] Mission plan of {craft.Id}: {next.Kind} to {next.Target} in {(next.T - PlannerFrame.Now) * DayS:F0} s, {next.Dv:F1} m/s, {refined.Length():F1} m/s with the burn time.");
    }

    // How far a burn may be off its place in the orbit, rad.
    private const double PlaceOff = 0.1 * PlanMath.Deg;

    /// <summary>When the orbit is over a place, nearest to a time, and how far it is from there at that time, rad.</summary>
    private static (UniverseTime Time, double Off) AtPlace(Orbit orbit, double3 place, UniverseTime near)
    {
        var s = orbit.GetStateVectorsAt(near);
        (double days, double off) = PlanMath.OverPlace(Vector(s.PositionCci) * 1e-3, Vector(s.VelocityCci) * 1e-3, Vector(place), 0.0, orbit.Parent.Mu / 1e9);
        return (Math.Abs(off) < PlaceOff ? near : near + new UniverseTime(days * DayS), off);
    }

    /// <summary>
    /// Keeps the burns made on their place in the orbit. A turn of the craft with thrusters changes the period a little, and over hundreds of turns before a departure that moves the craft far along its orbit.
    /// Called each frame.
    /// </summary>
    internal static void Guard()
    {
        // How long before the ignition it is left alone, s, and how often this looks, ms.
        const double AloneS = 30.0;
        const long EveryMs = 500;
        if (Environment.TickCount64 - _nodesMs < EveryMs)
            return;
        _nodesMs = Environment.TickCount64;
        PlannerAgain.Look();
        if (_nodes.Count == 0 && _lost.Count == 0)
            return;
        UniverseTime now = Universe.GetElapsedTime();
        FindLost(now);
        foreach ((string id, Node made) in new List<KeyValuePair<string, Node>>(_nodes))
        {
            Burn burn = made.Burn;
            Vehicle craft = burn.Vehicle;
            if (craft is not { IsDisposed: false } || Watched(id, craft, made, now) is not { } node)
            {
                _nodes.Remove(id);
                continue;
            }
            _nodes[id] = node;
            if (node.Loose)
                continue;
            // It is in the plan a frame after it was made.
            if (now > node.Time || !craft.FlightComputer.BurnPlan.TryGetBurn(burn) || craft.FlightComputer.Burn is not { } target || target.StartedAt.HasValue || (target.IgnitionTime - now).Seconds() < AloneS)
                continue;
            if (craft.Orbit is not { Eccentricity: < 1.0, Parent: { } parent } orbit || (parent is IOrbiter ? parent.Id : "") != node.Centre)
                continue;
            doubleQuat toParent = parent.GetCci2Cce().Inverse();
            double3 place = node.Place.Transform(toParent);
            (UniverseTime time, double first) = AtPlace(orbit, place, node.Time);
            // The place is behind the craft, or too close to turn for it: the next time round.
            if (Math.Abs(first) < PlaceOff)
                continue;
            if ((time - now).Seconds() < AloneS + (node.Time - target.IgnitionTime).Seconds())
                time += new UniverseTime(orbit.Period);
            var at = orbit.GetStateVectorsAt(time);
            double3 dv = node.Change.Transform(toParent).Transform(at.GetVlf2ParentCci().OrIdentity().Inverse());
            burn.Time = time;
            burn.DeltaVVlf = dv;
            InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = burn, FlightComputer = craft.FlightComputer, Autonomous = true });
            _nodes[id] = node with { Time = time, DvVlf = dv, Before = null };
            DefaultCategory.Log.Info($"[AFC] Mission plan of {id}: the burn moves by {(time - node.Time).Seconds():F1} s, because the craft is {first / PlanMath.Deg:F2} deg off its place.");
        }
    }

    // What is known of a burn now, or null when it is over: flown, cut short or taken out of the flight plan. Only one that has flown moves the plan on.
    private static Node? Watched(string id, Vehicle craft, Node node, UniverseTime now)
    {
        // A burn flown by hand can start late, and a part this small of a burn is none.
        const double LateS = 600.0, LeastShare = 0.05, AloneS = 30.0;
        // The game keeps a burn that stopped short, and a stage can take some seconds to light, so one that runs is over after this long without thrust, s.
        const double QuietS = 10.0;
        bool there = craft.FlightComputer.BurnPlan.TryGetBurn(node.Burn), burning = Burning(craft, node, now), past = !(node.Burn.Time > now);
        if (State(craft) is not { } state)
            return null;
        bool lights = burning && !node.Started;
        node = node with { Seen = node.Seen || there, Started = node.Started || burning };
        // Changed by the player or split into passes, or its time went by.
        if (!node.Loose && (node.Burn.Time != node.Time || node.Burn.DeltaVVlf != node.DvVlf || (past && !burning)))
            node = node with { Loose = true };
        double mu = craft.Parent.Mu / 1e9;
        // Against the start of the quiet time, because a weak engine changes little from one look to the next. A paused game says nothing of the engine, so only its own clock counts.
        if (lights || node.Still is not { } still || still.Coast.Centre != state.Centre || Turned(mu, still.Coast, state))
            node = node with { Still = still = (state, now) };
        double quiet = (now - still.Since).Seconds();
        // The coast up to the ignition. Thrusters that turn the craft move it a little.
        if (node.Before is not { } before || (before.Centre != node.Centre && !past) || (there && !past && !node.Started && craft.FlightComputer.Burn is not { StartedAt: not null } && ((craft.FlightComputer.Burn?.IgnitionTime ?? node.Burn.Time) - now).Seconds() > AloneS))
            return node with { Before = state };
        if (!(quiet > 0.0) || ((burning || (there ? !past : !node.Seen && !past)) && !(node.Started && quiet >= QuietS)))
            return node;
        double share = node.DvVlf.Length() is > 0.0 and var whole ? node.Burn.DeltaVVlf.Length() / whole : 1.0;
        // Out of the sphere since: an orbit does not leave it on its own.
        bool flown = state.Centre != node.Centre || before.Centre != node.Centre ? node.Started || (before.Centre == node.Centre && PlanNext.Shape(before.R, before.V, PlannerFrame.MuOf(node.Centre)).E < 1.0)
            : CraftBurn.Share(mu, before, node.Burn.Time.Seconds() / DayS, Vector(node.Change) * (1e-3 * share), state) > LeastShare;
        if (!flown)
            return there && now.Seconds() < node.Burn.Time.Seconds() + LateS ? node : null;
        if (_held.GetValueOrDefault(id) is { } held)
        {
            PlanFlight after = node.Made is { } made ? held.With(made) : held with { Due = true, Changed = null };
            Swap(held, after);
            // One that is finished already is for the flight before the burn.
            _work?.Stop.Cancel();
            _work = null;
            // The plan of the page has moved on, so its burn is worked out again.
            if (_craft == id)
                _doneMs = Environment.TickCount64 - FreshMs - 1;
            DefaultCategory.Log.Info($"[AFC] Mission plan of {id}: {node.Made?.Kind.ToString() ?? "burn"} flown.");
            if (node.Made is { Kind: NextKind.Departure } && state.Centre == node.Centre && state.Centre.Length > 0)
                PlannerAgain.CheckDeparture(craft, after, state);
        }
        return null;
    }

    private static bool Burning(Vehicle craft, Node node, UniverseTime now)
        => craft.FlightComputer.BurnPlan.TryGetBurn(node.Burn) && craft.FlightComputer.Burn is { StartedAt: not null } target && CraftBurn.Runs(target.IgnitionTime.Seconds(), node.Time.Seconds(), now.Seconds());

    // After a load the burns of the flight plan are other objects, with the time and the change of velocity they were saved with.
    private static void FindLost(UniverseTime now)
    {
        const int MostLooks = 60;
        const double NearS = 1.0, NearShare = 1e-3, NearMs = 0.05;
        foreach ((string id, (SavedNode saved, int looked)) in _lost.ToArray())
        {
            var dv = new double3(saved.DvVlf.X, saved.DvVlf.Y, saved.DvVlf.Z);
            Burn? burn = Find(id)?.FlightComputer.BurnPlan.Burns.Where(b => Math.Abs(b.Time.Seconds() - saved.TimeS) < NearS && (b.DeltaVVlf - dv).Length() < NearMs + NearShare * dv.Length())
                .OrderBy(b => Math.Abs(b.Time.Seconds() - saved.TimeS)).FirstOrDefault();
            if (burn != null)
                _nodes[id] = new Node(burn, saved.Centre, new double3(saved.Place.X, saved.Place.Y, saved.Place.Z), new double3(saved.Change.X, saved.Change.Y, saved.Change.Z), burn.Time, burn.DeltaVVlf)
                {
                    Made = saved.Kind is { } kind ? new NextBurn { Kind = kind, Centre = saved.Centre, Target = saved.Target, T = saved.T, Arrives = saved.Arrives ?? double.NaN, KeepsDates = saved.KeepsDates } : null,
                };
            if (burn != null || looked >= MostLooks || now.Seconds() > saved.TimeS)
                _lost.Remove(id);
            else
                _lost[id] = (saved, looked + 1);
        }
    }

    /// <summary>The craft flies the plan on the page from now on. On its way it keeps what is behind it and the leg it is on.</summary>
    public static void TakeShown(Vehicle craft)
    {
        if (TakeRefusal(craft).Length > 0 || PlannerSession.Solution is not { } s)
            return;
        PlanFlight? shown;
        bool changed = Shown(craft) == PlanShown.Changed;
        if (changed && Departed(craft.Id))
        {
            // The answer is for where the craft was when the search began.
            if (State(craft) is not { } now || PlannerSession.Rest is not { } rest || !rest.Fits(PlannerSession.System!, _held[craft.Id], s, now))
            {
                PlannerSession.SolveAgain(Ui.Logic.PlannerText.MovedOn);
                return;
            }
            shown = rest.Take(s);
        }
        else
            shown = Candidate(craft);
        if (shown?.Plan is not { } plan)
            return;
        shown = shown with { Plan = plan with { Flight = craft.Id } };
        if (!changed)
            PlannerSession.Unmark(craft.Id);
        _held[craft.Id] = shown;
        PlannerSession.Mark(shown.Plan);
        Clear();
    }

    /// <summary>Puts a flight of an older save in the place of the same one without events.</summary>
    internal static void Adopt(string craft, PlanFlight flight)
    {
        if (Held(craft) is not { Plan: null } held || flight.Plan == null)
            return;
        _held[craft] = held with { Plan = flight.Plan, Solved = flight.Solved };
        PlannerSession.Mark(flight.Plan);
        Clear();
    }

    public static void Drop(Vehicle craft)
    {
        _held.Remove(craft.Id);
        PlannerAgain.Stop();
        PlannerSession.Unmark(craft.Id);
        Clear();
    }

    #endregion

    #region Save

    internal static void OnSaveWritten(string oldSaveId, string newSaveId)
    {
        if (SaveLoadObserver.CurrentSaveDirectory is not { } folder)
            return;
        // A burn that runs is over before a load can find it again.
        var held = new Dictionary<string, PlanFlight>(_held, StringComparer.Ordinal);
        foreach ((string id, Node n) in _nodes)
            if (n is { Started: true, Made: { } made } && held.TryGetValue(id, out PlanFlight? own))
                held[id] = own.With(made);
        WriteOrDelete(Path.Combine(folder.FullName, FileName), held.Count > 0 ? held : null, newSaveId);
        WriteOrDelete(Path.Combine(folder.FullName, PageFileName), PlannerSession.ToKeep, newSaveId);
        Dictionary<string, SavedNode> burns = _lost.ToDictionary(l => l.Key, l => l.Value.Node);
        foreach ((string id, Node n) in _nodes)
            if (!n.Started && (!n.Loose || n.Made != null))
                burns[id] = new SavedNode(n.Centre, Vector(n.Place), Vector(n.Change), n.Burn.Time.Seconds(), Vector(n.Burn.DeltaVVlf), n.Made?.Kind, n.Made?.Target ?? "", n.Made?.T ?? 0.0, n.Made is { } m && double.IsFinite(m.Arrives) ? m.Arrives : null, n.Made?.KeepsDates ?? false);
        WriteOrDelete(Path.Combine(folder.FullName, BurnsFileName), burns.Count > 0 ? burns : null, newSaveId);
    }

    private static void WriteOrDelete<T>(string path, T? what, string saveId) where T : class
    {
        string temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            if (what == null)
            {
                File.Delete(path);
                return;
            }
            File.WriteAllText(temp, JsonSerializer.Serialize(what));
            File.Move(temp, path, overwrite: true);
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("planner:write:" + ex.GetType().Name, $"[AFC] {Path.GetFileName(path)} could not be written into save '{saveId}': {ex}");
        }
        finally
        {
            try
            {
                File.Delete(temp);
            }
            catch (IOException) { }
            catch (UnauthorizedAccessException) { }
        }
    }

    internal static void OnSaveLoaded()
    {
        _held.Clear();
        _nodes.Clear();
        _lost.Clear();
        PlannerAgain.Stop();
        Clear();
        if (SaveLoadObserver.CurrentSaveDirectory is not { } folder)
            return;
        string path = Path.Combine(folder.FullName, FileName), page = Path.Combine(folder.FullName, PageFileName), burns = Path.Combine(folder.FullName, BurnsFileName);
        try
        {
            if (File.Exists(burns))
                foreach ((string craft, SavedNode node) in JsonSerializer.Deserialize<Dictionary<string, SavedNode>>(File.ReadAllText(burns)) ?? new())
                    if (node is { Centre: not null })
                        _lost[craft] = (node, 0);
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("planner:readburns:" + ex.GetType().Name, $"[AFC] The places of the created burns in save '{SaveLoadObserver.CurrentSaveId}' could not be read: {ex}");
        }
        try
        {
            if (File.Exists(page) && JsonSerializer.Deserialize<MissionPlan>(File.ReadAllText(page)) is { Events.Count: > 1 } shown)
                PlannerSession.Restore(shown);
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("planner:readpage:" + ex.GetType().Name, $"[AFC] The mission plan on the page of save '{SaveLoadObserver.CurrentSaveId}' could not be read: {ex}");
        }
        if (!File.Exists(path))
            return;
        try
        {
            foreach ((string craft, PlanFlight flight) in JsonSerializer.Deserialize<Dictionary<string, PlanFlight>>(File.ReadAllText(path)) ?? new())
            {
                if (flight is { Legs.Count: > 0 } && flight.Stops.Count == flight.Legs.Count + 1 && flight.Leg >= 0 && flight.Leg < flight.Legs.Count)
                    _held[craft] = flight;
            }
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("planner:read:" + ex.GetType().Name, $"[AFC] The mission plans in save '{SaveLoadObserver.CurrentSaveId}' could not be read: {ex}");
        }
    }

    public static void RenameVehicle(string from, string to)
    {
        if (from == to)
            return;
        if (_nodes.Remove(from, out Node? node))
            _nodes[to] = node;
        if (_lost.Remove(from, out var lost))
            _lost[to] = lost;
        // The craft is in the plans of others too, as a place to meet.
        foreach ((string craft, PlanFlight flight) in _held.ToArray())
        {
            if (craft != from && flight.Stops.All(s => s.Body != from) && flight.Plan?.Events.Any(e => e.Body == from || e.Craft == from) != true)
                continue;
            _held.Remove(craft);
            _held[craft == from ? to : craft] = flight.Renamed(from, to);
        }
        PlannerSession.Rename(from, to);
        PlannerAgain.Stop();
        Clear();
    }

    #endregion

    /// <summary>Forgets the answer on the page, so the next <see cref="Poll"/> starts a new search.</summary>
    internal static void Clear()
    {
        // The worker holds no game object, so it may run out on its own.
        _work?.Stop.Cancel();
        _work = _done = null;
        Next = null;
        Flight = null;
        _craft = "";
        _candidate = default;
    }

    public static void Reset()
    {
        _held.Clear();
        _nodes.Clear();
        _lost.Clear();
        PlannerAgain.Stop();
        _compared = default;
        Clear();
    }

    private static V3 Vector(double3 v) => new(v.X, v.Y, v.Z);
}

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using AdvancedFlightComputer.Core;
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
    private static (PlanSolution? Of, string Craft, PlanFlight? Flight) _candidate, _shown;
    private static string _craft = "";

    /// <summary>A burn as created: its place and its change of velocity, common frame, with the values last given to it.</summary>
    private sealed record Node(Burn Burn, string Centre, double3 Place, double3 Change, UniverseTime Time, double3 DvVlf);

    private static readonly Dictionary<string, Node> _nodes = new(StringComparer.Ordinal);
    private static long _nodesMs;

    /// <summary>The next burn of the craft on the page, or null while there is no answer.</summary>
    public static NextBurn? Next { get; private set; }
    /// <summary>The plan that burn belongs to, with the leg the craft is on.</summary>
    public static PlanFlight? Flight { get; private set; }
    /// <summary>The expected cutoff error of that burn, m/s.</summary>
    public static double CutoffMs { get; private set; }

    public static bool Holds(Vehicle? craft) => craft != null && _held.ContainsKey(craft.Id);

    /// <summary>The craft holds a plan, and it is the solution shown. Its dates may have moved in flight.</summary>
    public static bool HoldsShown(Vehicle? craft, PlanSolution s)
    {
        if (craft == null || !_held.TryGetValue(craft.Id, out PlanFlight? held))
            return false;
        if (!ReferenceEquals(_shown.Of, s) || _shown.Craft != craft.Id)
            _shown = (s, craft.Id, PlanFlight.Of(PlannerSession.System!, s, craft.Id));
        return _shown.Flight is { } f && f.Stops.Count == held.Stops.Count && Math.Abs(f.Stops[0].LeaveDv - held.Stops[0].LeaveDv) < 0.5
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
        return sum + (Next is { Kind: NextKind.Departure or NextKind.Correction or NextKind.Phasing } burn ? burn.Dv : 0.0);
    }

    /// <summary>The body the craft is on its way to with the plan it holds, or empty.</summary>
    public static string OnTheWay(Vehicle? craft, PlanSystem system)
    {
        if (craft == null || !_held.TryGetValue(craft.Id, out PlanFlight? held) || Read(craft) is not { } now)
            return "";
        held = held.At(system, now);
        FlownLeg leg = held.Legs[held.Leg];
        // On the way out of the sphere of the body left, or on a coast that gets there.
        bool leaves = now.Centre != leg.Centre && now.Centre != leg.To && system.Find(now.Centre) is { } b && PlanNext.Shape(now.R, now.V, b.Mu).E >= 1.0;
        return leaves || PlanNext.Meets(system, leg, now) ? leg.To : "";
    }

    /// <summary>How many events of the plan on the page the craft has behind it.</summary>
    public static int Behind(Vehicle? craft) => craft != null && _held.TryGetValue(craft.Id, out PlanFlight? held) ? held.Leg : 0;

    /// <summary>The plan leaves from an orbit in another plane than the craft is in, as after a change to another craft.</summary>
    public static bool OtherOrbit(Vehicle? craft) => craft != null && PlannerSession.StartsAtCraft && PlannerSession.Plan is { Last: > 0 } plan && plan.Events[0].Parked is { } from && Read(craft) is { } now
        && V3.Dot(V3.Cross(now.R, now.V).Unit(), from.Normal.Unit()) < 0.9998;

    /// <summary>The held plan does not go on well from where the craft is.</summary>
    public static bool InTrouble => Next is { } next && (next.Ready
        ? Ui.Logic.PlannerText.Missed(next.Dv, next.PlannedDv) || (next.Kind == NextKind.Correction && next.Dv > Ui.Logic.PlannerText.LargeCorrection)
        : next.Why.StartsWith("OFF COURSE", StringComparison.Ordinal) || next.Why.StartsWith("PLAN LEAVES FROM", StringComparison.Ordinal) || next.Why.StartsWith("CRAFT IS NOT ON THE WAY", StringComparison.Ordinal) || next.Why.StartsWith("PERIAPSIS HAS PASSED", StringComparison.Ordinal));

    /// <summary>The solution on the page is not the plan the craft holds, and the craft can start it.</summary>
    public static bool CanTakeShown(Vehicle? craft) => craft != null && Holds(craft) && Candidate(craft) is { } shown && !Same(shown, _held[craft.Id]);

    private static bool Same(PlanFlight a, PlanFlight b) => a.Legs.Count == b.Legs.Count && a.Legs.Count > 0 && a.Legs[0] == b.Legs[0] && a.Stops[^1] == b.Stops[^1];

    /// <summary>The plan on the page as a flight, when it is solved inside its limits and starts at the craft in its orbit.</summary>
    private static PlanFlight? Candidate(Vehicle craft)
    {
        if (!PlannerSession.Solved || PlannerSession.Solution is not { } s || s.Plan.Last == 0 || !PlannerSession.StartsAtCraft || s.Plan.Events[0].FromSite || OtherOrbit(craft))
            return null;
        if (!ReferenceEquals(_candidate.Of, s) || _candidate.Craft != craft.Id)
            _candidate = (s, craft.Id, s.Holds ? PlanFlight.Of(PlannerSession.System!, s, craft.Id) : null);
        return _candidate.Flight;
    }

    /// <summary>Takes a finished burn and starts the next search. Called by the page each frame it draws.</summary>
    public static void Poll(Vehicle? craft)
    {
        if (craft is not { IsDisposed: false } || PlannerSession.System is not { } system || (_held.GetValueOrDefault(craft.Id) ?? Candidate(craft)) is not { } flight || Read(craft) is not { } now)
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
        if (_work is { Run.IsCompleted: true } ended)
        {
            _work = null;
            if (ended.Run.IsCompletedSuccessfully && ReferenceEquals(ended.Flight, flight))
            {
                (Flight, Next) = ended.Run.Result;
                CutoffMs = ended.Limits.CutoffMs + 1000.0 * ended.Limits.ShareError * Next.Change.Length;
                (_done, _doneMs) = (ended, Environment.TickCount64);
                // The leg only moves on, and a held plan remembers it.
                if (_held.ContainsKey(craft.Id) && Flight.Leg != flight.Leg)
                {
                    _held[craft.Id] = Flight;
                    _done = ended with { Flight = Flight };
                    flight = Flight;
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
            return (at, PlanNext.Find(system, at, now, limits, token));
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
        V3 h0 = V3.Cross(done.From.R, done.From.V), h1 = V3.Cross(now.R, now.V);
        static double Energy(in CraftState s, double m) => 0.5 * V3.Dot(s.V, s.V) - m / s.R.Length;
        double e0 = Energy(done.From, mu), scale = mu / Math.Min(done.From.R.Length, now.R.Length);
        return (h1 - h0).Length > OrbitShare * h0.Length || Math.Abs(Energy(now, mu) - e0) > OrbitShare * scale;
    }

    /// <summary>The craft on its coast, or null on the ground.</summary>
    private static CraftState? Read(Vehicle craft)
    {
        if (craft.Orbit is not { Parent: { } parent } orbit || craft.Situation.HasAnyContact())
            return null;
        doubleQuat toCommon = parent.GetCci2Cce();
        var state = orbit.GetStateVectorsAt(Universe.GetElapsedTime());
        return new CraftState(parent is IOrbiter ? parent.Id : "", Vector(state.PositionCci.Transform(toCommon)) * 1e-3, Vector(state.VelocityCci.Transform(toCommon)) * 1e-3, PlannerFrame.Now);
    }

    /// <summary>What a burn of the craft gets wrong. The engines stop on a frame, so a strong engine ends further off, and the pointing error grows with the burn.</summary>
    private static CraftLimits Limits(Vehicle craft)
    {
        const double LeastMs = 0.1, FrameS = 0.02, Share = 0.003;
        ReadOnlySpan<FiniteBurnPhase> phases = FiniteBurns.FullThrottlePhases(craft);
        double accel = FiniteBurns.HasThrust(phases) && craft.TotalMass > 0.0 ? phases[0].Thrust / craft.TotalMass : 0.0;
        double half = accel > 0.0 && Next is { Ready: true } burn ? 0.5 * burn.Dv / accel : 0.0;
        return new CraftLimits(LeastMs + FrameS * accel, Share, (PrepareS + half) / DayS);
    }

    private static (PlanSolution? Of, int Engines, double Mass, (double Seconds, double Dv)? Burn) _long;

    /// <summary>The length of the departure burn of this craft, s, and what it adds to the plan, m/s. Null when the plan does not leave from the craft in its orbit.</summary>
    public static (double Seconds, double Dv)? LongDeparture(Vehicle? craft, PlanSolution s)
    {
        if (craft is not { IsDisposed: false } || !PlannerSession.StartsAtCraft || OtherOrbit(craft) || PlannerSession.System is not { } system)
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
        if (PatchAt(craft, burn) == null)
            return "BURN NOT ON TRAJECTORY";
        return CommsGate.PlanRefusal(craft);
    }

    private static PatchedConic? PatchAt(Vehicle craft, NextBurn burn)
        => craft.FlightPlan.TryFindPatch(new UniverseTime(burn.T * DayS)) is { } patch && patch.Orbit?.Parent is { } parent && (parent is IOrbiter ? parent.Id : "") == burn.Centre ? patch : null;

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
        _nodes[craft.Id] = new Node(burn, next.Centre, there.PositionCci.Transform(common).NormalizeOrZero(), refined.Transform(there.GetVlf2ParentCci().OrIdentity()).Transform(common), at, refined);
        flight = flight.With(next);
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
        double mu = orbit.Parent.Mu;
        double3 h = double3.Cross(s.PositionCci, s.VelocityCci), r = s.PositionCci;
        double off = Math.Atan2(double3.Dot(double3.Cross(r, place), h) / h.Length(), double3.Dot(r, place));
        if (Math.Abs(off) < PlaceOff)
            return (near, off);
        // By the equation of Kepler. Steps by the speed at the place overshoot on a long ellipse.
        double3 toPe = double3.Cross(s.VelocityCci, h) / mu - r / r.Length();
        double e = toPe.Length(), pe = h.LengthSquared() / mu / (1.0 + e);
        double nu = e < 1e-9 ? 0.0 : Math.Atan2(double3.Dot(double3.Cross(toPe, r), h) / h.Length(), double3.Dot(toPe, r));
        double Since(double at) => PlanMath.TimeFromPeriapsis(e, pe, mu, Math.IEEERemainder(at, 2.0 * Math.PI)) * DayS;
        double wait = Math.IEEERemainder(Since(nu + off) - Since(nu), orbit.Period);
        return (near + new UniverseTime(wait), off);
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
        if (_nodes.Count == 0 || Environment.TickCount64 - _nodesMs < EveryMs)
            return;
        _nodesMs = Environment.TickCount64;
        UniverseTime now = Universe.GetElapsedTime();
        foreach ((string id, Node node) in new List<KeyValuePair<string, Node>>(_nodes))
        {
            Burn burn = node.Burn;
            Vehicle craft = burn.Vehicle;
            // Flown, taken out, or changed by the player.
            if (craft is not { IsDisposed: false } || burn.Time != node.Time || burn.DeltaVVlf != node.DvVlf || now > node.Time)
            {
                _nodes.Remove(id);
                continue;
            }
            // It is in the plan a frame after it was made.
            if (!craft.FlightComputer.BurnPlan.TryGetBurn(burn) || craft.FlightComputer.Burn is not { } target || target.StartedAt.HasValue || (target.IgnitionTime - now).Seconds() < AloneS)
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
            _nodes[id] = node with { Time = time, DvVlf = dv };
            DefaultCategory.Log.Info($"[AFC] Mission plan of {id}: the burn moves by {(time - node.Time).Seconds():F1} s, because the craft is {first / PlanMath.Deg:F2} deg off its place.");
        }
    }

    /// <summary>The craft flies the plan on the page from now on.</summary>
    public static void TakeShown(Vehicle craft)
    {
        if (Candidate(craft) is not { } shown)
            return;
        _held[craft.Id] = shown;
        Clear();
    }

    public static void Drop(Vehicle craft)
    {
        _held.Remove(craft.Id);
        Clear();
    }

    #endregion

    #region Save

    internal static void OnSaveWritten(string oldSaveId, string newSaveId)
    {
        if (SaveLoadObserver.CurrentSaveDirectory is not { } folder)
            return;
        WriteOrDelete(Path.Combine(folder.FullName, FileName), _held.Count > 0 ? _held : null, newSaveId);
        WriteOrDelete(Path.Combine(folder.FullName, PageFileName), PlannerSession.ToKeep, newSaveId);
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
        Clear();
        if (SaveLoadObserver.CurrentSaveDirectory is not { } folder)
            return;
        string path = Path.Combine(folder.FullName, FileName), page = Path.Combine(folder.FullName, PageFileName);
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
        if (from != to && _nodes.Remove(from, out Node? node))
            _nodes[to] = node;
        if (from == to || !_held.Remove(from, out PlanFlight? flight))
            return;
        // A leg that starts at the craft itself carries its name.
        _held[to] = flight with { Craft = to };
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
        _shown = default;
        Clear();
    }

    private static V3 Vector(double3 v) => new(v.X, v.Y, v.Z);
}

using System.Runtime.CompilerServices;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.MultiPass;
using AdvancedFlightComputer.Features.RcsTranslation;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Core;

/// <summary>
/// The control rule of the game for AFC. <c>Vehicle.ComputeAuthority</c> gives Full with signal, with an able crew in the command pod, or with Require Signal off.
/// Below Full AFC takes no new command and no edit of a guidance setting or a running program, as the stock flight computer does (<c>ControlsLockout</c>, <c>Vehicle.SetEnum</c>).
/// A player's burn is added, changed or deleted only with a signal (<see cref="PlanRefusal"/>), because <c>InputEvents.BurnUpdateData.Apply</c> drops it otherwise.
/// A program that a command started at Full flies to its end below Full, as a stock Auto burn does in <c>Vehicle.HoldWithoutSignal</c>, and the burns it adds count as made on board (<see cref="RegisterProgramBurn"/>).
/// Abort, stop, release and cancel always work, and so does deleting the burn of a running program, which ends it.
/// </summary>
internal static class CommsGate
{
    /// <summary>
    /// Set until the prefix on <c>Vehicle.HoldWithoutSignal</c> is applied, and when it could not be. Stock then cuts the engine and drops the track target of every craft below Full on each frame, so an armed program could not fly and stops at once instead of fighting stock.
    /// </summary>
    internal static bool SafeMode { get; set; } = true;

    /// <summary>The command gate: the craft has full control. Main thread only, because the refusal reads <c>CommsNetwork.Explain</c>.</summary>
    internal static bool MayCommand(Vehicle vehicle, out string refusal)
    {
        if (MayCommand(vehicle))
        {
            refusal = "";
            return true;
        }
        refusal = Refusal(vehicle);
        return false;
    }

    internal static bool MayCommand(Vehicle? vehicle) => vehicle != null && vehicle.Authority == ControlAuthority.Full;

    /// <summary>Whether a widget of the craft is locked, which is the same answer as <see cref="Lock"/>: no craft locks nothing.</summary>
    internal static bool Refuses(Vehicle? vehicle) => Refusal(vehicle).Length > 0;

    /// <summary>The fly gate of a running program on the main thread: the craft has full control, or it has any control and the program was armed at Full.</summary>
    internal static bool MayFly(Vehicle vehicle, bool armed)
    {
        ControlAuthority authority = vehicle.Authority;
        return authority == ControlAuthority.Full || (armed && !SafeMode && authority != ControlAuthority.None);
    }

    /// <summary>
    /// The fly gate of the vehicle workers: the craft has any control. <c>Vehicle.UpdateControl</c> writes the authority on the main thread while no worker runs, and the main thread publishes a worker command only for a program that <see cref="MayFly"/> lets fly.
    /// </summary>
    internal static bool HasControl(Vehicle vehicle)
    {
        ControlAuthority authority = vehicle.Authority;
        return authority == ControlAuthority.Full || (!SafeMode && authority != ControlAuthority.None);
    }

    #region Refusal text

    // The console asks once per widget, so the text is kept while the authority and the signal status stay the same, and for at most half a second, because the reason of a lost signal (CommsNetwork.Explain) changes with each network solve.
    private const long RefusalKeepMs = 500;
    private static Vehicle? _refusalVehicle;
    private static ControlAuthority _refusalAuthority;
    private static SignalStatus _refusalStatus;
    private static long _refusalAtMs;
    private static string _refusal = "";

    /// <summary>The stock reason why the craft takes no command, <c>Vehicle.NoFullControlTooltip</c>, in the capitals of the console. Empty at Full.</summary>
    internal static string Refusal(Vehicle? vehicle)
    {
        if (vehicle == null)
            return "";
        ControlAuthority authority = vehicle.Authority;
        if (authority == ControlAuthority.Full)
            return "";
        SignalStatus status = vehicle.Signal.Status;
        long now = Environment.TickCount64;
        if (ReferenceEquals(vehicle, _refusalVehicle) && authority == _refusalAuthority && status == _refusalStatus
            && now - _refusalAtMs < RefusalKeepMs)
            return _refusal;
        string why = vehicle.NoFullControlTooltip.Format();
        _refusal = string.IsNullOrWhiteSpace(why) ? "NO CONTROL." : why.Trim().ToUpperInvariant();
        _refusalVehicle = vehicle;
        _refusalAuthority = authority;
        _refusalStatus = status;
        _refusalAtMs = now;
        return _refusal;
    }

    /// <summary>
    /// Why the craft starts no guidance now, or empty. Under Signal Delay a start acts at once, and a command sent before it, such as FLY BURN, would arrive later and take the craft from the guidance it overtook.
    /// Guidance that flies already is not held up, because the command on its way meets it in any case.
    /// </summary>
    internal static string StartRefusal(Vehicle vehicle)
    {
        string refusal = Refusal(vehicle);
        return refusal.Length > 0 || VehicleControlOwnership.HolderOf(vehicle) == ControlClaimant.Guidance || InputEvents.HeldFor(vehicle).Count == 0
            ? refusal : PageText.CommandsOnTheWay;
    }

    /// <summary>
    /// Why the game drops a burn the player adds, changes or deletes now, or empty. <c>InputEvents.BurnUpdateData.Apply</c> asks only for the signal, so a craft without power but with a link can still be planned for.
    /// </summary>
    internal static string PlanRefusal(Vehicle vehicle)
    {
        if (CommandDelay.ReachOf(vehicle, Universe.Rules) != CommandReach.NoSignal)
            return "";
        string refusal = Refusal(vehicle);
        // The authority follows the signal one frame later and can still read Full here.
        return refusal.Length > 0 ? refusal : CommsStatusText.NoSignalTooltip(vehicle.Signal.Status).Format().ToUpperInvariant();
    }

    /// <summary>The command gate on a page commit (<see cref="CommsCommitGate"/>).</summary>
    internal static CommitSpec Gate(CommitSpec commit, Vehicle? vehicle)
        => vehicle == null ? commit : CommsCommitGate.Apply(commit, Refusal(vehicle));

    /// <summary>
    /// Disables the widgets drawn inside it while the craft takes no command, and shows the stock reason on the last of them when hovered, as <c>Part.ShowContextMenu</c> does for its refused items.
    /// </summary>
    internal static LockScope Lock(Vehicle? vehicle, string label = "") => new(Refusal(vehicle), label);

    /// <summary>The same for a widget with a refusal of its own, such as <see cref="PlanRefusal"/>. An empty refusal locks nothing.</summary>
    internal static LockScope Lock(string refusal, string label) => new(refusal, label);

    internal readonly struct LockScope : IDisposable
    {
        private readonly string _refusal;
        private readonly string _label;

        internal LockScope(string refusal, string label)
        {
            _refusal = refusal;
            _label = label;
            if (refusal.Length > 0)
                ImGui.BeginDisabled();
        }

        internal bool Locked => _refusal.Length > 0;

        public void Dispose()
        {
            if (_refusal.Length == 0)
                return;
            ImGui.EndDisabled();
            if (ImGui.IsItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
                ConsoleUi.Card(_label, _refusal);
        }
    }

    #endregion

    #region Authority log

    // The last authority seen of each craft that AFC flies, so a change is logged once and not on every frame.
    private static readonly Dictionary<Vehicle, ControlAuthority> _authoritySeen = new(ReferenceEqualityComparer.Instance);

    /// <summary>The number of authority changes logged since the last reset, and the last line. Read by the harness tests.</summary>
    internal static int AuthorityChangesLogged { get; private set; }

    internal static string LastAuthorityLine { get; private set; } = "";

    /// <summary>
    /// Logs one line when the authority of a craft changes while AFC holds a claim on it or stock Auto flies a burn of an armed program.
    /// Called once per vehicle tick on the main thread, after the vehicle solvers.
    /// </summary>
    internal static void NoteAuthority(Vehicle vehicle)
    {
        ControlAuthority now = vehicle.Authority;
        // Compared before the watch ends, because a split in the input drain can change the authority and a later hook of the same frame can end the claim before the next tick.
        if (_authoritySeen.TryGetValue(vehicle, out ControlAuthority was) && was != now)
            LogAuthorityChange(vehicle, was, now);
        if (AfcFlies(vehicle))
            _authoritySeen[vehicle] = now;
        else
            _authoritySeen.Remove(vehicle);
    }

    private static void LogAuthorityChange(Vehicle vehicle, ControlAuthority was, ControlAuthority now)
    {
        string outcome = now == ControlAuthority.Full ? "AFC takes new commands again"
            : ProgramHolds(vehicle) ? "armed program keeps flying, new AFC commands wait for full control"
            : "AFC takes no new commands";
        LastAuthorityLine = $"[AFC] {vehicle.Id}: authority {was} -> {now} (signal {vehicle.Signal.Status}); {outcome}";
        AuthorityChangesLogged++;
        DefaultCategory.Log.Info(LastAuthorityLine);
    }

    // ProgramHolds answers false at authority None and in safe mode, so a drop to None would end the watch before its line.
    private static bool AfcFlies(Vehicle vehicle)
    {
        if (VehicleControlOwnership.HolderOf(vehicle) != ControlClaimant.None)
            return true;
        FlightComputer fc = vehicle.FlightComputer;
        return fc.BurnMode == FlightComputerBurnMode.Auto && IsProgramBurn(vehicle, fc.BurnPlan.FindFirstExecutableBurn());
    }

    internal static void OnVehicleDisposed(Vehicle vehicle) => _authoritySeen.Remove(vehicle);

    #endregion

    #region Programs

    private sealed class ProgramBurn(UniverseTime time, Brutal.Numerics.double3 deltaVVlf)
    {
        public readonly UniverseTime Time = time;
        public readonly Brutal.Numerics.double3 DeltaVVlf = deltaVVlf;
    }

    // Weak, because a burn the player deletes or a save load replaces must not be kept alive by this table.
    private static ConditionalWeakTable<Burn, ProgramBurn> _programBurns = new();

    /// <summary>
    /// Records a burn that an armed program added, with the time and delta-V it was added with, and marks its queued changes as made on board, so they need no signal and no Signal Delay holds them.
    /// Call it right after the burn is created and added or queued.
    /// </summary>
    internal static void RegisterProgramBurn(Burn burn)
    {
        _programBurns.AddOrUpdate(burn, new ProgramBurn(burn.Time, burn.DeltaVVlf));
        MakeQueuedChangesAutonomous(burn);
    }

    // The constructor of Burn queues an ordinary change of its own. Without signal that change alone would raise the red stock alert that commands are refused, also for a burn added directly to the flight computer.
    private static void MakeQueuedChangesAutonomous(Burn burn)
    {
        ref InputEvents.TypedBuffer<InputEvents.BurnUpdateData> buffer = ref InputEvents.BurnUpdateBuffer;
        InputEvents.BurnUpdateData[] queued = buffer.Get().ToArray();
        buffer.Reset();
        foreach (InputEvents.BurnUpdateData change in queued)
            buffer.Add(ReferenceEquals(change.Burn, burn) ? change with { Autonomous = true } : change);
    }

    /// <summary>Whether <paramref name="burn"/> is an unflown step of a program that runs now, so deleting it cancels the program.</summary>
    internal static bool OfRunningProgram(Vehicle vehicle, Burn burn)
        => (MultiPassRegistry.TryGet(vehicle.Id, out MultiPassExecution? pass) && ReferenceEquals(pass.CurrentBurn, burn) && Runs(pass))
            || (RcsExecRegistry.TryGet(vehicle.Id, out RcsExecution? rcs) && rcs.IsActive && ReferenceEquals(rcs.ActiveBurn, burn))
            || GuidanceWindow.RunsBurn(vehicle, burn);

    /// <summary>
    /// Whether the execution has been started. Its first pass is a plan of the player until somebody flies it, and every later pass follows one that flew.
    /// A first pass that a propellant stop removed is planned again by the execution itself, which leaves it a program burn.
    /// </summary>
    internal static bool Runs(MultiPassExecution pass)
        => pass.PassIndex > 0 || pass.PassArmed || IsUnchangedProgramBurn(pass.CurrentBurn);

    /// <summary>Whether <paramref name="burn"/> is a burn an armed program added and nobody changed since. A burn edited afterwards is the player's burn again.</summary>
    internal static bool IsUnchangedProgramBurn(Burn? burn)
        => burn != null && _programBurns.TryGetValue(burn, out ProgramBurn? added)
            && added.Time == burn.Time && added.DeltaVVlf == burn.DeltaVVlf;

    /// <summary>
    /// The burn is new and still on its way to the craft under Signal Delay, so the craft has no version of it (<c>Burn.VersionOnBoard</c>).
    /// <see cref="StockBurnMode"/> reads it before it selects or gives back Auto below full control.
    /// </summary>
    public static bool WaitsForUpload(Burn? burn) => burn != null && !burn.VersionOnBoard.HasValue;

    /// <summary>The same before the arrival time. The game clears the mark only in the next vehicle step after it, while a command that arrives with the burn applies already.</summary>
    internal static bool StillOnItsWay(Burn burn)
        => WaitsForUpload(burn) && burn.UploadArrives is UniverseTime arrives && arrives > Universe.GetElapsedTime();

    /// <summary>
    /// Whether an armed AFC program flies the craft, so the stock signal hold must leave it alone: guidance or an RCS burn holds the craft, or stock Auto flies a burn that an armed program added and that nobody changed since.
    /// Main thread only, because it reads the ownership and the registries.
    /// </summary>
    internal static bool ProgramHolds(Vehicle vehicle)
    {
        if (SafeMode || vehicle.Authority == ControlAuthority.None)
            return false;
        // AFC hand flying is the player's own input and gets no exception, so stock cuts its engine below full control as it cuts the engine key (Vehicle.OnKey).
        if (VehicleControlOwnership.HolderOf(vehicle) is ControlClaimant.Guidance or ControlClaimant.RcsTranslation)
            return true;
        FlightComputer fc = vehicle.FlightComputer;
        if (fc.BurnMode != FlightComputerBurnMode.Auto)
            return false;
        return IsProgramBurn(vehicle, fc.BurnPlan.FindFirstExecutableBurn());
    }

    /// <summary>Whether <paramref name="burn"/> belongs to an armed program and nobody changed it since: a registered program burn, the current pass of a MultiPass execution, or the burn of an RCS execution.</summary>
    /// <remarks>
    /// The MultiPass registry answers only for a burn the table has no record of, as after a save load, because its match by time and delta-V magnitude is looser than the record.
    /// </remarks>
    internal static bool IsProgramBurn(Vehicle vehicle, Burn? burn)
    {
        if (burn == null)
            return false;
        if (_programBurns.TryGetValue(burn, out _))
            return IsUnchangedProgramBurn(burn);
        return RegistryOwns(vehicle, burn);
    }

    // MultiPass and RCS executions come back from their files after a save load, when the burn table above is empty.
    // A MultiPass execution keeps the time and delta-V of its current pass, so a pass the player changed later is not its burn any more.
    // Its first pass is a plan of the player; only a later pass, planned after an earlier one flew, belongs to an armed program.
    // An RCS execution is started only by a burn mode request at full control (RcsExecutor.OnBurnModeSetEnum).
    // The tolerances MultiPassExecution.TryResolveCurrentBurn finds the pass with after a save load.
    private const double PassTimeMatchS = 0.05;
    private const double PassDvMatchMs = 0.1;

    private static bool RegistryOwns(Vehicle vehicle, Burn burn)
    {
        if (MultiPassRegistry.TryGet(vehicle.Id, out MultiPassExecution? pass) && pass.PassIndex > 0
            && pass.CurrentBurnTimeSec is double time && pass.CurrentBurnDvMagnitudeMs is double dv
            && Math.Abs(burn.Time.Seconds() - time) < PassTimeMatchS && Math.Abs(burn.DeltaVVlf.Length() - dv) < PassDvMatchMs)
            return true;
        return RcsExecRegistry.TryGet(vehicle.Id, out RcsExecution? rcs) && ReferenceEquals(rcs.ActiveBurn, burn);
    }

    private static int _programPress;

    /// <summary>While open, a burn mode request comes from an armed program and not from the player (StockBurnMode.ProgramAuto). Main thread only.</summary>
    internal static bool InProgramPress => _programPress > 0;

    internal static ProgramPressScope ProgramPress()
    {
        _programPress++;
        return default;
    }

    internal readonly struct ProgramPressScope : IDisposable
    {
        public void Dispose()
        {
            if (_programPress > 0)
                _programPress--;
        }
    }

    #endregion

    internal static void Reset()
    {
        _programBurns = new ConditionalWeakTable<Burn, ProgramBurn>();
        _refusalVehicle = null;
        _refusal = "";
        _programPress = 0;
        _authoritySeen.Clear();
        AuthorityChangesLogged = 0;
        LastAuthorityLine = "";
    }
}

using AdvancedFlightComputer.Core;
using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Features.AutoStage;

// Which parts the next row would throw overboard, without activating it.
// Mirrors Vehicle.Split: a decoupler sheds the subtree below the child side of its connection.
// Only the shape is cached, per vehicle, because only the shape is fixed between tree and sequence edits.
internal static class JettisonAnalysis
{
    // Scratch for the control-loss guard, which is not cached.
    private static readonly HashSet<Part> _guardSet = new();

    // Null when the row is not a pure jettison: it lights an engine, or sheds nothing predictable.
    public static IReadOnlySet<Part>? GetPendingJettison(Vehicle vehicle, StagingState state)
    {
        int generation = StagingHelpers.SequenceGeneration;
        // The part count catches tree changes the sequence generation misses, such as a decouple from a part menu.
        int partCount = vehicle.Parts.Count;
        Sequence? next = FairingJettison.NextAutomaticSequence(vehicle, state);
        int sequenceNumber = next?.Number ?? -1;

        if (state.JettisonGeneration != generation
            || state.JettisonPartCount != partCount
            || state.JettisonSequenceNumber != sequenceNumber)
        {
            // The key is written before the rebuild, so a throw mid-rebuild leaves the set unusable until the inputs change instead of throwing again every frame.
            state.JettisonGeneration = generation;
            state.JettisonPartCount = partCount;
            state.JettisonSequenceNumber = sequenceNumber;
            state.JettisonValid = false;
            state.JettisonValid = Rebuild(vehicle, next, state.JettisonSet);
        }

        return state.JettisonValid ? state.JettisonSet : null;
    }

    private static bool Rebuild(Vehicle vehicle, Sequence? target, HashSet<Part> jettisonSet)
    {
        jettisonSet.Clear();

        if (target == null)
            return Decline(vehicle, "nothing left to stage");
        int number = target.Number;

        bool anyDecoupler = false;
        ReadOnlySpan<Part> parts = target.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            foreach (ISequenced module in parts[i].InSequence(number))
            {
                if (module is EngineController)
                    return Decline(vehicle, $"sequence {number} lights an engine");

                if (module is not Decoupler decoupler)
                    continue;

                switch (GetJettisonedRoot(decoupler, out Part? root))
                {
                    case Separation.Predicted:
                        anyDecoupler = true;
                        AddSubtree(root!, jettisonSet);
                        break;
                    case Separation.None:
                        break;
                    case Separation.Unpredictable:
                        return Decline(vehicle, $"sequence {number} has a decoupler whose separation cannot be predicted");
                }
            }
        }

        if (!anyDecoupler)
            return Decline(vehicle, $"sequence {number} separates nothing");

        if (DebugConfig.AutoStage)
        {
            int engines = 0;
            foreach (Part part in jettisonSet)
                engines += part.SubtreeModules.Get<EngineController>().Length;
            DefaultCategory.Log.Debug(
                $"[AFC] Spent-stage jettison armed on '{vehicle.Id}': sequence {number} would shed {jettisonSet.Count} part(s) carrying {engines} engine(s).");
        }

        return true;
    }

    // Hold automatic separation when the retained parts would lose usable stock control.
    public static bool WouldSeparateLastControl(Vehicle vehicle)
    {
        SequenceList seqList = vehicle.Parts.SequenceList;
        Sequence? next = FindSequence(seqList, seqList.GetNextSequenceNumber());
        return next != null && WouldSeparateLastControl(vehicle, next);
    }

    internal static bool WouldSeparateLastControl(Vehicle vehicle, Sequence next)
    {
        _guardSet.Clear();
        ReadOnlySpan<Part> parts = next.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            foreach (ISequenced module in parts[i].InSequence(next.Number))
                CollectGuardDrop(vehicle, module);
        }

        return GuardWouldLoseControl(vehicle);
    }

    internal static bool WouldSeparateLastControl(Vehicle vehicle, IReadOnlyList<ISequenced> pendingDecouplers)
    {
        _guardSet.Clear();
        foreach (ISequenced module in pendingDecouplers)
            CollectGuardDrop(vehicle, module);
        return GuardWouldLoseControl(vehicle);
    }

    private static void CollectGuardDrop(Vehicle vehicle, ISequenced module)
    {
        if (module is Decoupler decoupler && ReferenceEquals(decoupler.Parent.FullPart.Tree, vehicle.Parts)
            && GetJettisonedRoot(decoupler, out Part? root) == Separation.Predicted)
            AddSubtree(root!, _guardSet);
    }

    private static bool GuardWouldLoseControl(Vehicle vehicle)
    {
        try
        {
            return _guardSet.Count > 0
                && StageControl.Evaluate(vehicle, _guardSet, exclude: true) != VehicleControl.Controllable
                && StageControl.Evaluate(vehicle) == VehicleControl.Controllable;
        }
        finally
        {
            _guardSet.Clear();
        }
    }

    private static Sequence? FindSequence(SequenceList seqList, int number)
    {
        foreach (Sequence sequence in seqList.Sequences)
        {
            if (sequence.Number == number)
                return sequence;
        }
        return null;
    }

    private static bool Decline(Vehicle vehicle, string reason)
    {
        if (DebugConfig.AutoStage)
            DefaultCategory.Log.Debug($"[AFC] No spent-stage jettison on '{vehicle.Id}': {reason}.");
        return false;
    }

    // The crossfeed case: a booster whose own engine is spent may still feed the core.
    // Live, not cached, so the caller runs it as the last gate before staging.
    //
    // Only an engine that stays aboard counts as fed (#174).
    // A recoverable booster carries its own pod, whose tank the core's RCS thrusters can reach.
    // RCS losing a tank it happened to reach is no reason to keep a spent booster, and counting it held every such booster until the player staged by hand.
    public static bool CarriesOffUsablePropellant(Vehicle vehicle, IReadOnlySet<Part> jettison, out string? reason)
    {
        reason = null;
        ReadOnlySpan<MoleState> moleStates = vehicle.Parts.Moles.States;

        _stayingEngineCores.Clear();
        Span<EngineController> engines = vehicle.Parts.Modules.Get<EngineController>();
        for (int i = 0; i < engines.Length; i++)
        {
            if (jettison.Contains(engines[i].Parent.FullPart) || engines[i].Rockets == null)
                continue;
            foreach (Rocket rocket in engines[i].Rockets)
                foreach (RocketCore core in rocket.Cores)
                    _stayingEngineCores.Add(core);
        }

        try
        {
            return FeedsStayingEngine(jettison, moleStates, out reason) || CrossesFuelLink(vehicle, jettison, moleStates, out reason);
        }
        finally
        {
            // Cleared on the way out, so the scratch set does not pin a shed stage's cores.
            _stayingEngineCores.Clear();
        }
    }

    // Scratch for the crossfeed gate: the cores of every engine that stays aboard.
    private static readonly HashSet<RocketCore> _stayingEngineCores = new();

    private static bool FeedsStayingEngine(IReadOnlySet<Part> jettison, ReadOnlySpan<MoleState> moleStates, out string? reason)
    {
        reason = null;
        foreach (Part part in jettison)
        {
            // SubtreeModules, because a tank usually sits on a sub-part of the tree part.
            Span<Tank> tanks = part.SubtreeModules.Get<Tank>();
            for (int i = 0; i < tanks.Length; i++)
            {
                Tank tank = tanks[i];
                if (!tank.PropellantUseEnabled || !tank.RoleAffinity.IsSet(ConsumerRole.Engine))
                    continue;
                if (tank.ComputeSubstanceMass(moleStates) <= 0f)
                    continue;

                // ResourceManager.CreateOrders populates AvailableConsumers before QualifiesForOrder, so check PropellantUseEnabled, RoleAffinity, and Mix explicitly.
                foreach ((ResourceManager manager, int _) in tank.AvailableConsumers)
                {
                    if (manager.Consumer is not PlumbedCore consumer || !_stayingEngineCores.Contains(consumer))
                        continue;
                    if (!tank.ContainsAny(manager.Mix))
                        continue;

                    reason = $"a tank on '{part.DisplayName}' still feeds the engine on '{consumer.Parent.FullPart.DisplayName}', which stays aboard";
                    return true;
                }
            }
        }
        return false;
    }

    // Hold only on a fuel link that allows flow from the jettisoned side into the staying side while usable engine propellant remains on the jettisoned side.
    private static bool CrossesFuelLink(Vehicle vehicle, IReadOnlySet<Part> jettison, ReadOnlySpan<MoleState> moleStates, out string? reason)
    {
        reason = null;
        ReadOnlySpan<FuelLink> links = vehicle.Parts.FuelLinks.Links;
        bool checkedPropellant = false;
        bool jettisonHasEnginePropellant = false;
        for (int i = 0; i < links.Length; i++)
        {
            FuelLink link = links[i];
            if (!link.Enabled)
                continue;
            bool aIn = jettison.Contains(link.PartA.FullPart);
            bool bIn = jettison.Contains(link.PartB.FullPart);
            if (aIn == bIn)
                continue;

            Part donor = aIn ? link.PartA : link.PartB;
            if (!link.AllowsFlowFrom(donor))
                continue;
            if (!checkedPropellant)
            {
                checkedPropellant = true;
                foreach (Part p in jettison)
                {
                    Span<Tank> tanks = p.SubtreeModules.Get<Tank>();
                    for (int t = 0; t < tanks.Length; t++)
                    {
                        if (tanks[t].PropellantUseEnabled && tanks[t].RoleAffinity.IsSet(ConsumerRole.Engine)
                            && tanks[t].ComputeSubstanceMass(moleStates) > 0f)
                        {
                            jettisonHasEnginePropellant = true;
                            break;
                        }
                    }
                    if (jettisonHasEnginePropellant)
                        break;
                }
            }
            if (!jettisonHasEnginePropellant)
                continue;

            reason = $"an enabled fuel link from '{donor.FullPart.DisplayName}' still feeds propellant across the separation";
            return true;
        }

        return false;
    }

    private enum Separation { Predicted, None, Unpredictable }

    internal static Part? PredictedJettisonRoot(Decoupler decoupler)
    {
        GetJettisonedRoot(decoupler, out Part? root);
        return root;
    }

    private static Separation GetJettisonedRoot(Decoupler decoupler, out Part? root)
    {
        root = null;

        // Mirrors the guard in Decoupler.SetIsActive.
        // IsActive never flips, so a spent decoupler is recognised by its connector having lost the connection.
        if (!decoupler.IsEnabled)
            return Separation.None;

        Part.Connection? connection = decoupler.Connector.Connection;
        if (connection == null)
            return Separation.None;

        // Raw parts, not FullPart: Vehicle.Split tests these same two.
        Part near = decoupler.Connector.ConnectionPart;
        Part far = connection.OtherPart(near);

        // Vehicle.Split keeps whichever endpoint is not a tree child of the other.
        // When neither or both are, its pick depends on connector order, so no side is predicted.
        bool nearIsParent = near.TreeChildren.Contains(far);
        bool farIsParent = far.TreeChildren.Contains(near);
        if (nearIsParent == farIsParent)
            return Separation.Unpredictable;

        root = nearIsParent ? far : near;
        return Separation.Predicted;
    }

    // Launch clamps never leave with a stage: on the pad the mount hangs under the bottom stage of a craft rooted on its rocket (LaunchClamps), and stays.
    private static void AddSubtree(Part root, HashSet<Part> into)
    {
        if (!LaunchClamps.IsClamp(root))
            into.Add(root);
        PartTreeChildrenIterator iterator = new PartTreeChildrenIterator(root);
        while (true)
        {
            Part? node = iterator.GetNextNode();
            if (node == null)
                break;
            if (!LaunchClamps.IsClamp(node))
                into.Add(node);
        }
    }
}

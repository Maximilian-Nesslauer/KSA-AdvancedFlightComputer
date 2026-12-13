using System.Text.RegularExpressions;

// The catch standby's decisions are pure rules, checked on their own (IgnitionSearchChecks): one thrust ceiling for a plan and its searches (CatchThrustReserve.BuildCeiling,
// Holds), what a search's answer does (IgnitionSearchRules.Answer) and when a catch is committed (IgnitionSearchRules.Committed). The mode code that asks them needs the
// game and is in no test project, so it could go back to another rule with every check passing. This reads its source: each call, in its method, as it has to be.
// It says the rules are asked, not that the game does what they say.
internal static partial class CatchWiring
{
    [GeneratedRegex(@"//[^\n]*")]
    private static partial Regex Comment();

    [GeneratedRegex(@"\s+")]
    private static partial Regex Space();

    // File, the method's declaration, what its body must hold (spaces aside), and what goes wrong without it.
    private static readonly (string File, string Method, string Code, string Why)[] Calls =
    [
        ("Modes/SixDof.cs", "RebuildRequest PrepareRebuild(", "sharedThrustShare: sizedOn?.PlanThrustShare ?? double.NaN", "a search's problem takes the ceiling of the guidance its plan is for"),
        ("Modes/CatchIgnitionSearch.cs", "void DispatchIgnitionSearch(", "PrepareRebuild(vehicle, parent, siteCci, xo, now, g.Nodes, sizedOn: g,", "a search is sized on the guidance flying"),
        ("Adapters/Scvx/SixDof/Ksa6DofSetup.cs", "bool TryBuild(", "CatchThrustReserve.BuildCeiling(reserve, engineLit: engineLit && cfg.CoastIntervals == 0, shared: sharedThrustShare)", "the problem is built on the shared ceiling"),
        ("Adapters/Scvx/SixDof/Ksa6DofGuidance.cs", "bool AdoptPlan(", "!HoldsThrust(plan)", "a guidance refuses a plan over its ceiling"),
        ("Adapters/Scvx/SixDof/Ksa6DofGuidance.cs", "bool HoldsThrust(", "CatchThrustReserve.Holds(plan.U, plan.Nodes, plan.CoastIntervals, _cfg.Tmax, _cfg.PlanThrustCeilingShare)", "that ceiling is its own"),
        ("Modes/CatchIgnitionSearch.cs", "void ApplyIgnitionSearch(", "IgnitionSearchRules.Answer(found, job.DispatchedAt, now,", "an answer's age counts from when it was asked"),
        ("Modes/CatchIgnitionSearch.cs", "void ApplyIgnitionSearch(", "samePlan: job.Generation == _s.SixDofRestartGeneration", "an answer from before a restart is known as one"),
        ("Modes/CatchIgnitionSearch.cs", "void ApplyIgnitionSearch(", "underCeiling: job.Plan == null || g.HoldsThrust(job.Plan)", "an answer's plan is held against the ceiling"),
        ("Modes/CatchIgnitionSearch.cs", "void DispatchIgnitionSearch(", "IgnitionSearchRules.WallBudgetS(IgnitionSearchRules.ExpectedWallS(msPerIteration, tests), simPerWall);", "a search ends before its answer is too old"),
        ("Modes/SixDofStandby.cs", "bool StartSixDofStandby(", "DropIgnitionLock(now);", "a standby restart drops the lock"),
        ("Modes/SixDofStandby.cs", "bool StartSixDofStandby(", "_s.SixDofRestartGeneration++;", "a standby restart is a new plan"),
        ("Modes/CatchIgnitionSearch.cs", "void DropIgnitionLock(", "_s.IgnitionSearchLockedAt = double.NaN;", "dropping the lock drops it"),
        ("Modes/CatchApproach.cs", "bool CatchHandoverCommitted(", "committed = IgnitionSearchRules.Committed(_s.IgnitionSearchLockedAt);", "committed reads the lock in force"),
        ("Modes/CatchProbe.cs", "double StandbyStaleAge(", "now - Math.Max(published.SolvedAt, _s.CatchStandbyProbeDoneAt);", "a plan's age counts from its own solve, not from when it was put in"),
        ("Modes/Bellyflop.cs", "partial class GuidanceWindow", "BellyflopHandoverPlanAgeS = IgnitionSearchRules.HandoverPlanAgeS;", "the hand-over and a search's answer share one age limit"),
        ("Modes/TouchdownSwitchesMode.cs", "StandbyKeepAction StandbyKeepRule(", "CatchApproachRules.StandbyKeep(StandbyKeepApplies(), stale, drifted,", "a stale standby plan is kept by the rule checked (CatchRetroKeep)"),
        ("Modes/TouchdownSwitchesMode.cs", "bool KeepStandbyPlan(", "StandbyKeepRule(published, now, stale, drifted) != StandbyKeepAction.Keep", "the keep asks that rule"),
        ("Modes/TouchdownSwitchesMode.cs", "bool WarmRestartStandbyFromPlan(", "StandbyKeepRule(published, now, stale, drifted) != StandbyKeepAction.RestartFromPlan", "the restart from the plan asks it too"),
        ("Modes/TouchdownSwitchesMode.cs", "double RetroCatchHandoverAgeS(", "CatchApproachRules.RetroHandoverAgeS(TouchdownSwitches.RetroKeep, RetroCatch,", "the glide's hand-over age is the rule checked"),
        ("Modes/ThreeDof.cs", "void StepEntryTouchdownOwn(", "if (!SixDofStandbyReady(now, RetroCatchHandoverAgeS()))", "the glide's hand-over takes a plan by that age, else the no-plan backstop runs"),
        ("Modes/ThreeDof.cs", "void CheckPendingEntryTouchdownHandoff(", "!SixDofStandbyReady(SimNow(), RetroCatchHandoverAgeS())", "the glide's claim takes the plan its hand-over asked for"),
        ("Modes/Bellyflop.cs", "void StepBellyflop(", "double[] xAim = CatchFallRules.AimState(x, bf.AimOffsetLocal.X, bf.AimOffsetLocal.Y);", "the fall is planned to its aim, on the aim's side of the catch"),
        ("Modes/Bellyflop.cs", "void StepBellyflop(", "CatchFallRules.BearingHeld(fall, bearing, noseNow, keptNose, bf.CatchNoseTurned)", "the bearing comes round with the nose"),
        ("Modes/Bellyflop.cs", "void StepBellyflop(", "double catchYawRefDeg = CatchFallRules.YawRefDeg(noseTo, bearing, bf.CatchNoseTurned, DefaultBellyflopConfig.YawMaxDeg);", "the yaw wanted is the nose's heading off the bearing"),
        ("Modes/Bellyflop.cs", "void StepBellyflop(", "cfg.YawRefDeg = catchYawRefDeg;", "the plans pull the nose to it"),
        ("Modes/Bellyflop.cs", "void StepBellyflop(", "_s.Catch.BellyflopNose = double.NaN; if (double.IsFinite(noseTo)) KeepCatchNose(vehicle, parent, frame, bf, fall, x14, noseTo, noseNow);", "the take-over chooses the nose's heading itself"),
        ("Modes/Bellyflop.cs", "void StepBellyflopTouchdown(", "isCatch, marginLow, marginLeadMax, committed);", "the hand-over is told whether the catch is committed"),
        ("Modes/Bellyflop.cs", "void StepBellyflopTouchdown(", "SayCatchFallPlace(vehicle, parent, \"touchdown guidance starts to plan\", warn: true);", "a nose not round in time is said"),
        ("Modes/CatchApproach.cs", "CatchFallSite CatchFallSiteNow(", "return new CatchFallSite(open.X, open.Y, line.X, line.Y, fittingNose, fittingSpan, CatchApproachRules.CatchFromOpenSide);", "the rules get the open side and the lines as they stand"),
        ("Modes/CatchApproach.cs", "double BellyflopNoseNow(", "Math.Atan2(nose.Y, nose.X)", "the nose's heading is from east, as the rules take it"),
    ];

    /// <summary>Every call that is not there, with what goes wrong without it.</summary>
    public static List<string> Faults()
    {
        string root = Path.Combine(PrintfTextCalls.SourceRoot(), "Features", "Guidance");
        return [.. Calls.Where(c => !Squeeze(Body(File.ReadAllText(Path.Combine(root, c.File)), c.Method)).Contains(Squeeze(c.Code), StringComparison.Ordinal))
            .Select(c => c.Why + " (" + c.File + ", " + c.Method + "...)")];
    }

    /// <summary>The code from a declaration to the end of what it declares, without its comments; empty where it is not declared.</summary>
    private static string Body(string source, string declaration)
    {
        string code = Comment().Replace(source, "");
        int from = code.IndexOf(declaration, StringComparison.Ordinal);
        if (from < 0)
            return "";
        for (int i = from, depth = 0; i < code.Length; i++)
        {
            depth += code[i] is '{' or '(' ? 1 : code[i] is '}' or ')' ? -1 : 0;
            if (depth == 0 && (code[i] is ';' or '}'))
                return code[from..(i + 1)];
        }
        return code[from..];
    }

    private static string Squeeze(string code) => Space().Replace(code, "");
}

using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    // The control rule on a page commit: without full control no verb commands the craft, but deleting, cancelling, warping and page links still work.
    private static void CommsCommitGateRules()
    {
        const string why = "NO SIGNAL: OUT OF RANGE OF EVERY GROUND STATION AND RELAY.";
        var create = new CommitSpec("CREATE BURN", FlownBy.StockAuto, Act: () => { });
        Check("full control leaves the commit as it is", ReferenceEquals(CommsCommitGate.Apply(create, ""), create));

        CommitSpec refused = CommsCommitGate.Apply(create, why);
        Check("a create is refused with the stock reason", !refused.Enabled && refused.Refusal == why && refused.AnswerStatus == why);
        Check("the refusal is on the verb card", refused.VerbCard.StartsWith(why, StringComparison.Ordinal));

        var ends = new CommitSpec("G-FOLD", FlownBy.Afc, PressEnds: true, EndsLabel: "END ASCENT", Act: () => { });
        Check("a press that ends a mode by starting another is refused", !CommsCommitGate.Apply(ends, why).Enabled);

        var plans = new CommitSpec("CREATE BURN", FlownBy.StockAuto, Act: () => { }, Plans: true);
        Check("a plan verb stays enabled, because it needs no full control", CommsCommitGate.Apply(plans, why).Enabled);
        Check("a plan verb still gates a secondary that commands", !CommsCommitGate.Apply(plans with { Secondary = new CommitAction(PlanVerbs.FlyPass(2), "", "", () => { }, Danger: false) }, why).Secondary!.Enabled);

        var statusOnly = CommitSpec.StatusOnly("STOCK AUTO: BURN", true, FlownBy.StockAuto);
        Check("a status without a verb gets no refusal", CommsCommitGate.Apply(statusOnly, why).Refusal.Length == 0);

        var delete = new CommitAction(PlanVerbs.DeleteBurn, "", "", () => { }, Ungated: true);
        var fly = new CommitAction(PlanVerbs.FlyPass(2), "", "", () => { }, Danger: false);
        var next = new CommitAction("TRANSFER >", "", "", () => { }, Danger: false, Lead: true);
        Check("delete stays enabled", CommsCommitGate.Apply(create with { Secondary = delete }, why).Secondary!.Enabled);
        Check("a page link stays enabled", CommsCommitGate.Apply(create with { Secondary = next }, why).Secondary!.Enabled);
        Check("fly pass is refused", !CommsCommitGate.Apply(create with { Secondary = fly }, why).Secondary!.Enabled);
        Check("a command secondary carries the reason", CommsCommitGate.Apply(statusOnly with { Secondary = fly }, why).Secondary!.Refusal == why);
        Check("a destination out of range names the range it needs", PageText.DestinationNoSignal("Luna", false, "363.30 Mm") == "NO DIRECT SIGNAL AT Luna: OUT OF RANGE, NEEDS 363.30 Mm");
        Check("a destination without a known range says only that", PageText.DestinationNoSignal("Luna", false, "") == "NO DIRECT SIGNAL AT Luna: OUT OF RANGE");
        Check("a craft without an antenna says that", PageText.DestinationNoSignal("Luna", true, "") == "NO DIRECT SIGNAL AT Luna: NO ANTENNA");
        Check("the FLY line counts down to the loss", PageText.FlyBeforeSignalLoss(754.0) == "NO SIGNAL AT IGNITION: FLY WITHIN 12m 34s");
        Check("the FLY line says when a press arrives too late", PageText.FlyBeforeSignalLoss(-2.0) == "NO SIGNAL AT IGNITION: TOO LATE TO FLY");

        var flyBurn = new CommitSpec(PlanVerbs.FlyBurn, FlownBy.StockAuto, Tooltip: "tip", Act: () => { });
        CommitSpec now = flyBurn.WithSignalLoss(754.0);
        Check("FLY stays lit while the signal runs out", now.Lit && now.AnswerInWarnInk && now.VerbCard == PageText.FlyNowCard + "\n\ntip");
        Check("no loss leaves FLY as it is", ReferenceEquals(flyBurn.WithSignalLoss(null), flyBurn) && ReferenceEquals(flyBurn.WithFuelFact(""), flyBurn));
        CommitSpec late = flyBurn.WithSignalLoss(-2.0);
        Check("a FLY that comes too late is not lit and says why", late.Enabled && !late.Lit && late.VerbCard == PageText.FlyTooLateCard + "\n\ntip");
        CommitSpec dry = now.WithFuelFact("FUEL SHORT");
        Check("the signal loss keeps the footer over a fuel warning", dry.AnswerStatus == now.AnswerStatus);
        Check("the fuel warning stays on the card and off the highlight", !dry.Lit && dry.VerbCard == PageText.FlyNowCard + "\n\nFUEL SHORT\n\ntip");
        CommitSpec aim = (flyBurn with { Caution = "TURN TOO SLOW" }).WithSignalLoss(754.0);
        Check("a pointing warning goes behind the signal loss", aim.AnswerStatus == now.AnswerStatus && aim.Behind == "TURN TOO SLOW" && !aim.Lit);
        CommitSpec empty = (flyBurn with { Caution = "TURN TOO SLOW" }).WithFuelFact("FUEL SHORT");
        Check("without a loss the fuel warning leads", empty.AnswerStatus == "FUEL SHORT" && !empty.Lit && empty.VerbCard.StartsWith(PageText.OutlineStillWorks, StringComparison.Ordinal));
        Check("a status without a verb takes no fuel warning", statusOnly.WithFuelFact("FUEL SHORT").AnswerStatus == statusOnly.Status);
        Check("a press-ends primary keeps its own secondary rule", !CommsCommitGate.Apply(ends with { Secondary = fly }, why).Secondary!.Enabled);
    }
}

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
        Check("a destination out of range names the range it needs", PageText.DestinationNoSignal("Luna", false, "363.30 Mm") == "NO SIGNAL AT Luna: OUT OF RANGE, NEEDS 363.30 Mm");
        Check("a destination without a known range says only that", PageText.DestinationNoSignal("Luna", false, "") == "NO SIGNAL AT Luna: OUT OF RANGE");
        Check("a craft without an antenna says that", PageText.DestinationNoSignal("Luna", true, "") == "NO SIGNAL AT Luna: NO ANTENNA");
        Check("the FLY line counts down to the loss", PageText.FlyBeforeSignalLoss(754.0) == "NO SIGNAL AT IGNITION: FLY WITHIN 12m 34s");
        Check("the FLY line says when a press arrives too late", PageText.FlyBeforeSignalLoss(-2.0) == "NO SIGNAL AT IGNITION: TOO LATE TO FLY");
        Check("a press-ends primary keeps its own secondary rule", !CommsCommitGate.Apply(ends with { Secondary = fly }, why).Secondary!.Enabled);
    }
}

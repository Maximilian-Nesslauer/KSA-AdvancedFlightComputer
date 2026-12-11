namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>
/// The control rule of the game applied to a page commit: without full control a craft takes no new command, but a press that removes a burn, cancels, stops a warp or only moves to another page still works.
/// Planning works too, as stock planning does (InputEvents.BurnUpdateData.Apply keeps a burn added or changed without full control and marks it not uploaded), so a verb that only solves or adds burns is not refused. Flying such a burn needs full control again.
/// A primary verb that ends the running mode is refused too, because it ends the mode only by starting another one; the STOP verb of the head ends a mode at any time.
/// </summary>
internal static class CommsCommitGate
{
    /// <summary>The commit with <paramref name="refusal"/> on every verb that commands the craft, or the commit unchanged when <paramref name="refusal"/> is empty.</summary>
    public static CommitSpec Apply(CommitSpec commit, string refusal)
    {
        if (refusal.Length == 0)
            return commit;
        CommitSpec gated = commit;
        if (commit.Verb.Length > 0 && commit.Act != null && !commit.Plans)
            gated = gated with { Refusal = refusal };
        if (commit.Secondary is { } second && Commands(second))
            gated = gated with { Secondary = second with { Refusal = refusal } };
        return gated;
    }

    /// <summary>Whether a secondary verb sends a command to the craft. A page link leads to another page and an ungated verb removes, cancels or stops.</summary>
    public static bool Commands(CommitAction second) => second.Verb.Length > 0 && second.Act != null && !second.Lead && !second.Ungated;
}

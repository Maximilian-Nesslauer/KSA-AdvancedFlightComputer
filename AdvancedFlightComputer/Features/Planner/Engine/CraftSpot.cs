namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>Where a craft is on a map of coasts.</summary>
/// <param name="At">From the centre of the map, km, common frame.</param>
/// <param name="Near">The body on the map whose sphere the craft is in, the centre too, or null on a coast about the star and outside the sphere of the centre.</param>
/// <param name="NearAt">Where that body is on the map.</param>
/// <param name="Outside">The craft is not in the sphere of the centre of the map.</param>
public readonly record struct CraftSpot(V3 At, PlanBody? Near, V3 NearAt, bool Outside)
{
    /// <param name="centre">What the map is about, or null for the star.</param>
    /// <returns>Null at a body that the planner has left out, because its place is not known here.</returns>
    public static CraftSpot? Of(PlanSystem system, PlanBody? centre, in CraftState now)
    {
        V3 body = V3.Zero;
        PlanBody? near = null, at = now.Centre.Length > 0 ? system.Find(now.Centre) : null;
        if (at == null && now.Centre.Length > 0)
            return null;
        for (; at != null && at != centre; at = at.Parent)
        {
            body += at.Orbit.At(now.T).R;
            near = at;
        }
        // The loop ends at the star when the centre is not on the way there.
        return at == centre ? new CraftSpot(body + now.R, near ?? centre, body, false) : new CraftSpot(body + now.R - centre!.FromStar(now.T), null, V3.Zero, true);
    }

    /// <summary>The share of its time on a leg that is over, 0 to 1, or null before and after it.</summary>
    public static double? Progress(PlanSolution s, int leg, double now)
        => leg >= 0 && leg < s.Legs.Count && s.Span(leg) is var (from, to) && to > from && now >= from && now <= to ? (now - from) / (to - from) : null;
}

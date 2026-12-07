using AdvancedFlightComputer.Guidance.Scvx.Ascent;

/// <summary>
/// The plan's vertical rise through the pad clearance (AscentProblem.PadClearanceM, 2026-12-07): the same problem solved with node 0 alone pinned straight up, as before, and with every first-stage node up to the clearance pinned, as the game now asks for on every pad ascent. Shared by the --ascent, --ascent-high-twr and --ascent-solids checks.
///
/// What it holds the pinned plan to: it converges (or is usable, where the unpinned plan is only usable); its thrust is straight up - the pad's zenith turning with the body - at every node until it is above the clearance, so the flight's pad hold, which lets go there, finds the plan where it left it; and what that costs, against the unpinned plan, is printed and kept under <c>maxCostShare</c> of the mass to orbit.
/// </summary>
internal static class AscentPadClearanceCheck
{
    /// <summary>How the plan rises through the clearance: the largest angle of its thrust off the pad's zenith at any node below the clearance, deg; the angle at the first node at or above it, deg (the plan where the flight lets its pad hold go); that node's height above lift-off, m; and how many nodes of the first stage it holds within 0.01 deg of straight up from lift-off.</summary>
    internal readonly record struct Rise(double MaxOffBelowDeg, double OffAtClearanceDeg, double ClearanceNodeHeightM, int VerticalNodes);

    internal static Rise Measure(AscentProblem p, AscentSolution s, double clearanceM)
    {
        double r0 = Math.Sqrt(p.R0[0] * p.R0[0] + p.R0[1] * p.R0[1] + p.R0[2] * p.R0[2]);
        double[] up0 = [p.R0[0] / r0, p.R0[1] / r0, p.R0[2] / r0];
        double maxBelow = 0.0, atClear = double.NaN, clearHeight = double.NaN;
        int vertical = 0;
        bool stillVertical = true;
        for (int k = 0; k < s.Nodes && s.NodeStage[k] == 0; k++)
        {
            double x = s.Position[3 * k], y = s.Position[3 * k + 1], z = s.Position[3 * k + 2];
            double height = Math.Sqrt(x * x + y * y + z * z) - r0;
            double off = OffZenithDeg(p, up0, s, k);
            if (stillVertical && off < 0.01)
                vertical++;
            else
                stillVertical = false;
            if (height < clearanceM)
                maxBelow = Math.Max(maxBelow, off);
            else if (double.IsNaN(atClear))
            {
                atClear = off;
                clearHeight = height;
            }
        }
        return new Rise(maxBelow, atClear, clearHeight, vertical);
    }

    /// <summary>The angle of node <paramref name="k"/>'s thrust off the pad's zenith at its time, deg.</summary>
    internal static double OffZenithDeg(AscentProblem p, AscentSolution s, int k)
    {
        double r0 = Math.Sqrt(p.R0[0] * p.R0[0] + p.R0[1] * p.R0[1] + p.R0[2] * p.R0[2]);
        return OffZenithDeg(p, [p.R0[0] / r0, p.R0[1] / r0, p.R0[2] / r0], s, k);
    }

    // The node's thrust against the pad's zenith at its time, turned with the body about z.
    private static double OffZenithDeg(AscentProblem p, double[] up0, AscentSolution s, int k)
    {
        (double sin, double cos) = Math.SinCos(p.Omega * s.Time[k]);
        double ux = cos * up0[0] - sin * up0[1], uy = sin * up0[0] + cos * up0[1], uz = up0[2];
        double tx = s.Throttle[3 * k], ty = s.Throttle[3 * k + 1], tz = s.Throttle[3 * k + 2];
        double tn = Math.Sqrt(tx * tx + ty * ty + tz * tz);
        if (!(tn > 0.0))
            return double.NaN;
        double c = Math.Clamp((tx * ux + ty * uy + tz * uz) / tn, -1.0, 1.0);
        return Math.Acos(c) * 180.0 / Math.PI;
    }

    /// <summary>
    /// Solve <paramref name="p"/> without and with the clearance pinned, print both, and check the pinned one. <paramref name="p"/> must have no PadClearanceM of its own. Returns the pinned solution.
    /// </summary>
    internal static AscentSolution Compare(string label, AscentProblem p, double clearanceM, double maxCostShare,
                                           Action<string, bool, string> check, bool requireConverged = true)
    {
        AscentSolution before = AscentScvx.Solve(p);
        AscentProblem pinned = p.WithPadClearance(clearanceM);
        var phases = new List<string>();
        AscentSolution after = AscentScvx.Solve(pinned, onPhase: phases.Add);
        Rise was = before.Nodes > 0 ? Measure(p, before, clearanceM) : default;
        Rise now = after.Nodes > 0 ? Measure(p, after, clearanceM) : default;
        double cost = before.Nodes > 0 && after.Nodes > 0 ? before.FinalMass - after.FinalMass : double.NaN;
        Console.WriteLine($"  {label}, pad clearance {clearanceM:F0} m:");
        Console.WriteLine($"    node 0 pinned:     {before.Message}, {before.Iterations} it"
            + (before.Nodes > 0 ? $", {before.FinalMass / 1000.0:F3} t to orbit, stage 1 {before.BurnTime[0]:F1} s; {was.OffAtClearanceDeg:F2} deg off vertical at {was.ClearanceNodeHeightM:F0} m, {was.MaxOffBelowDeg:F2} deg at most below the clearance" : ""));
        Console.WriteLine($"    clearance pinned:  {after.Message}, {after.Iterations} it"
            + (after.Nodes > 0 ? $", {after.FinalMass / 1000.0:F3} t to orbit, stage 1 {after.BurnTime[0]:F1} s; {now.VerticalNodes} nodes straight up, the first above the clearance at {now.ClearanceNodeHeightM:F0} m, {now.OffAtClearanceDeg:F2} deg off" : ""));
        foreach (string phase in phases)
            Console.WriteLine($"    -- {phase}");
        Console.WriteLine($"    cost of the vertical rise: {cost:F1} kg ({100.0 * cost / Math.Max(1.0, before.FinalMass):F3} % of the mass to orbit)");

        check($"{label}: pinned plan {(requireConverged ? "converged" : "usable")}", requireConverged ? after.Converged : after.Usable, after.Message);
        if (after.Nodes == 0)
            return after;
        check($"{label}: straight up below the clearance", now.MaxOffBelowDeg < 0.05,
              $"{now.MaxOffBelowDeg:F3} deg at most (node 0 alone: {was.MaxOffBelowDeg:F2} deg)");
        check($"{label}: straight up to the clearance", now.VerticalNodes >= 2 && now.ClearanceNodeHeightM >= clearanceM && now.OffAtClearanceDeg < 0.05,
              $"{now.VerticalNodes} nodes, to {now.ClearanceNodeHeightM:F0} m");
        check($"{label}: the rise costs under {100.0 * maxCostShare:F1} % to orbit", double.IsFinite(cost) && cost < maxCostShare * before.FinalMass,
              $"{cost:F1} kg");
        check($"{label}: still in orbit", Math.Abs(after.TerminalResidual[0]) < 150.0 && Math.Abs(after.TerminalResidual[1]) < 0.2,
              $"{after.TerminalResidual[0]:F1} m, {after.TerminalResidual[1]:F3} m/s");
        return after;
    }
}

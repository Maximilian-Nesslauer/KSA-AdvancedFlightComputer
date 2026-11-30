#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using AdvancedFlightComputer.Api;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Guidance.Gfold;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using Brutal.Numerics;
using KSA;

// What other mods read of the plan a craft flies (Api.PlannedTrajectories): chosen and packed here, once per new plan, on the main thread.
public static partial class GuidanceWindow
{
    /// <summary>
    /// Confirms or withdraws the plan other mods read for <paramref name="vehicle"/> (Api.PlannedTrajectories), from the guidance step after the modes stepped.
    /// The plan published is the one the craft flies:
    ///  - touchdown guidance's last plan counted as flown, while it flies one (not a standby's, not after the plan, when the craft flies to contact);
    ///  - else the G-FOLD descent's plan;
    ///  - else nothing.
    /// It catches its own faults: one withdraws the publication and is logged once, and never counts as a failed guidance step, so a packing bug cannot cost the flight.
    /// </summary>
    internal static void PublishTrajectory(Vehicle vehicle)
    {
        try
        {
            PublishTrajectoryCore(vehicle);
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce($"guidance-publish-{vehicle?.Id}:{ex.GetType().Name}",
                $"[AFC] Guidance could not publish the planned trajectory of '{vehicle?.Id}' for other mods: {ex}");
            try
            {
                if (vehicle != null)
                    PlannedTrajectories.Withdraw(vehicle);
            }
            catch
            {
                // Withdrawing touches only AFC's own table.
            }
        }
    }

    private static void PublishTrajectoryCore(Vehicle vehicle)
    {
        if (vehicle == null || vehicle.IsDisposed || !VehicleAutopilotState.TryGet(vehicle, out VehicleAutopilotState state)
            || vehicle.Orbit?.Parent is not IParentBody parent)
        {
            if (vehicle != null)
                PlannedTrajectories.Withdraw(vehicle);
            return;
        }
        double now = SimNow();
        VehicleAutopilotState previous = _s;
        try
        {
            _s = state;
            Ksa6DofPlan touchdown = state.SixDofLastPublishedPlan;
            if (state.Active && !state.SixDofStandby && !state.SixDofToContact && touchdown != null
                && now - touchdown.SolveTime < touchdown.Duration)
            {
                PlannedTrajectories.Confirm(vehicle, touchdown, now, id => PackTouchdown(vehicle, parent, touchdown, id, now));
                return;
            }
            GfoldTrajectory descent = state.GfoldPlan;
            if (state.LandingPhase == LandingPhase.GfoldDescent && descent != null && state.GfoldPlanSiteCcf.LengthSquared() > 0.0
                && now <= state.GfoldPlanStart + descent.TimeOfFlight)
            {
                PlannedTrajectories.Confirm(vehicle, descent, now, id => PackGfold(parent, descent, id, now));
                return;
            }
            PlannedTrajectories.Withdraw(vehicle);
        }
        finally
        {
            _s = previous;
        }
    }

    // The published frame at the site of the plan, in CCF: east-north-up, from the same CCI frame the touchdown model is flown in, at this instant.
    private static PlannedTrajectoryLayout.Header FrameHeader(IParentBody parent, double3 originCci, long id, int source, int flags, double adoptedAt,
        double ignition, double3 aim, out KsaFrameBridge.SiteFrame frame)
    {
        frame = KsaFrameBridge.BuildSiteFrame(originCci);
        doubleQuat cci2Ccf = parent.GetCci2Ccf();
        double3 originCcf = originCci.Transform(cci2Ccf);
        double3 lla = parent.GetLlaFromCcf(originCcf);
        return new PlannedTrajectoryLayout.Header(id, source, flags, adoptedAt, ignition, parent.MeanRadius,
            lla.X, LandingSites.LandingSiteFile.NormalizeLonDeg(lla.Y), originCcf.Length() - parent.MeanRadius,
            Tuple(originCcf), Tuple(frame.Ex.Transform(cci2Ccf)), Tuple(frame.Ey.Transform(cci2Ccf)), Tuple(frame.Ez.Transform(cci2Ccf)), Tuple(aim));
    }

    private static (double X, double Y, double Z) Tuple(double3 v) => (v.X, v.Y, v.Z);

    /// <summary>
    /// A touchdown plan as published: node times from the plan's solve, the centre of mass and its surface velocity from the nodes, the KSA body's nose and +Y
    /// from each node's attitude through the craft's model axes now (KsaFrameBridge.BodyAxes), and the acceleration as a finite difference that never blends across
    /// ignition. The frame is the site's at the live LAND AT site, as the plan is read in flight.
    /// </summary>
    private static double[] PackTouchdown(Vehicle vehicle, IParentBody parent, Ksa6DofPlan plan, long id, double now)
    {
        int n = plan.Nodes;
        const int nx = Dynamics6Dof.NX;
        if (n < 2 || plan.X == null || plan.X.Length < n * nx)
            return null;
        double3 siteCci = SiteDirCciAt(parent, 0) * (parent.MeanRadius + SiteTerrainHeight(parent));
        int flags = PlannedTrajectoryLayout.FlagEndsOnAim | (_s.SixDofRestartOpenLoop ? PlannedTrajectoryLayout.FlagOpenLoop : 0);
        double ignition = plan.HasCoast && plan.Coast > 0.0 ? plan.IgnitionTime : double.NaN;
        PlannedTrajectoryLayout.Header header = FrameHeader(parent, siteCci, id, PlannedTrajectoryLayout.SourceTouchdown, flags, now, ignition,
            new double3(0.0, 0.0, _s.SixDofTargetComAltM), out _);

        KsaFrameBridge.BodyAxes(vehicle, out double3 mx, out double3 my, out double3 mz);
        var t = new double[n];
        var r = new double[3 * n];
        var v = new double[3 * n];
        var nose = new double[3 * n];
        var bodyY = new double[3 * n];
        var mass = new double[n];
        for (int k = 0; k < n; k++)
        {
            int o = k * nx;
            t[k] = plan.SolveTime + plan.NodeTime(k);
            for (int i = 0; i < 3; i++)
            {
                r[3 * k + i] = plan.X[o + Dynamics6Dof.IR + i];
                v[3 * k + i] = plan.X[o + Dynamics6Dof.IV + i];
            }
            double qw = plan.X[o + Dynamics6Dof.IQ], qx = plan.X[o + Dynamics6Dof.IQ + 1], qy = plan.X[o + Dynamics6Dof.IQ + 2], qz = plan.X[o + Dynamics6Dof.IQ + 3];
            double qn = Math.Sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
            if (!(qn > 1e-9) || !double.IsFinite(qn))
                return null;
            KsaFrameBridge.QuatToMatrix(qw / qn, qx / qn, qy / qn, qz / qn, out double3 c0, out double3 c1, out double3 c2);
            // KSA body X and Y in model coordinates are (mx.X, my.X, mz.X) and (mx.Y, my.Y, mz.Y); the columns take them to the site.
            double3 bx = c0 * mx.X + c1 * my.X + c2 * mz.X;
            double3 by = c0 * mx.Y + c1 * my.Y + c2 * mz.Y;
            nose[3 * k] = bx.X; nose[3 * k + 1] = bx.Y; nose[3 * k + 2] = bx.Z;
            bodyY[3 * k] = by.X; bodyY[3 * k + 1] = by.Y; bodyY[3 * k + 2] = by.Z;
            mass[k] = plan.X[o + Dynamics6Dof.IM];
        }
        // Equal node times would make the difference infinite; the layout refuses them anyway.
        return PlannedTrajectoryLayout.Pack(header, t, r, v, null, nose, bodyY, mass, plan.HasCoast ? plan.CoastIntervals : 0);
    }

    /// <summary>
    /// A G-FOLD plan as published: its X-up frame (up, west, south: KsaGfold.BuildFrame) turned into east-north-up, the acceleration its own command plus gravity,
    /// and the nose along the commanded thrust, which is where the craft points.
    /// </summary>
    private static double[] PackGfold(IParentBody parent, GfoldTrajectory plan, long id, double now)
    {
        int n = plan.Nodes;
        if (n < 2 || plan.Position == null || plan.Velocity == null || plan.AccelCmd == null || plan.Mass == null)
            return null;
        double3 siteCci = _s.GfoldPlanSiteCcf.Transform(parent.GetCcf2Cci());
        double gravity = parent.Mu / siteCci.LengthSquared();
        // ENU from X-up (up, west, south): east = -y, north = -z, up = x.
        static double3 Enu(double[] g) => new(-g[1], -g[2], g[0]);
        double3 aim = plan.LandingPoint is { Length: >= 3 } lp ? Enu(lp) : new double3(double.NaN, double.NaN, double.NaN);
        PlannedTrajectoryLayout.Header header = FrameHeader(parent, siteCci, id, PlannedTrajectoryLayout.SourceGfold,
            PlannedTrajectoryLayout.FlagEndsOnAim, now, double.NaN, aim, out _);

        var t = new double[n];
        var r = new double[3 * n];
        var v = new double[3 * n];
        var a = new double[3 * n];
        var nose = new double[3 * n];
        var mass = new double[n];
        for (int k = 0; k < n; k++)
        {
            if (plan.Position[k] is not { Length: >= 3 } p || plan.Velocity[k] is not { Length: >= 3 } u || plan.AccelCmd[k] is not { Length: >= 3 } c)
                return null;
            t[k] = _s.GfoldPlanStart + k * plan.Dt;
            double3 rk = Enu(p), vk = Enu(u), ck = Enu(c);
            r[3 * k] = rk.X; r[3 * k + 1] = rk.Y; r[3 * k + 2] = rk.Z;
            v[3 * k] = vk.X; v[3 * k + 1] = vk.Y; v[3 * k + 2] = vk.Z;
            a[3 * k] = ck.X; a[3 * k + 1] = ck.Y; a[3 * k + 2] = ck.Z - gravity;
            double cn = ck.Length();
            double3 dir = cn > 1e-9 ? ck * (1.0 / cn) : new double3(0.0, 0.0, 1.0);
            nose[3 * k] = dir.X; nose[3 * k + 1] = dir.Y; nose[3 * k + 2] = dir.Z;
            mass[k] = plan.Mass[k];
        }
        return PlannedTrajectoryLayout.Pack(header, t, r, v, a, nose, null, mass);
    }
}

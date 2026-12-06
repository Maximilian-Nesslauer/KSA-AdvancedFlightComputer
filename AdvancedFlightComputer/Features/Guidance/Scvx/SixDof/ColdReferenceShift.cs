namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// Moves a cold-solve reference along with the craft between spread iterations.
/// Position, velocity and mass shift together in the site frame, because replacing only node zero leaves a false jump across the first interval that the solver then has to answer for.
/// </summary>
public static class ColdReferenceShift
{
    public static void Apply(double[] reference, int nodes, double sigma, ReadOnlySpan<double> observed)
        => Apply(reference, nodes, sigma, observed, 0, 0.0);

    /// <summary>As above for a plan that opens with a coast (Scvx6DofConfig.CoastIntervals), whose nodes are not evenly spaced in time.</summary>
    public static void Apply(double[] reference, int nodes, double sigma, ReadOnlySpan<double> observed,
                             int coastIntervals, double coastSigma)
        => Apply(reference, nodes, sigma, observed, coastIntervals, coastSigma, keepEnd: false);

    /// <summary>
    /// As above; with <paramref name="keepEnd"/> the position and velocity shift is taken back out over the burn along a cubic whose rate is the velocity's (see the body), from all of it at the ignition node (node 1 without
    /// a coast) to none at the end, so the reference's end stays where the last plan had it. For a catch (Scvx6DofConfig.HasCatch): its funnel tangents and box faces
    /// are chosen from the reference, and the full shift moved the end by dx + dv sigma, 20 to 90 m at the 2026-11-28 hand-overs, beside or into the boxes round the
    /// catch point; the warm re-solves then chose faces that shut the catch point out, paid slack, and settled on plans lit near 1 km that used all the propellant
    /// (--catch-replay). The terminal constraints hold the end at the target either way, so this moves only the linearisation point.
    /// </summary>
    public static void Apply(double[] reference, int nodes, double sigma, ReadOnlySpan<double> observed,
                             int coastIntervals, double coastSigma, bool keepEnd)
    {
        const int stride = Dynamics6Dof.NX;
        if (nodes < 2 || reference.Length != nodes * stride || observed.Length < stride || !(sigma > 0))
            throw new ArgumentException("The cold reference needs a complete trajectory and a positive duration.");

        const int r = Dynamics6Dof.IR, v = Dynamics6Dof.IV;
        double dx = observed[r] - reference[r];
        double dy = observed[r + 1] - reference[r + 1];
        double dz = observed[r + 2] - reference[r + 2];
        double dvx = observed[v] - reference[v];
        double dvy = observed[v + 1] - reference[v + 1];
        double dvz = observed[v + 2] - reference[v + 2];
        double dm = observed[Dynamics6Dof.IM] - reference[Dynamics6Dof.IM];

        // The terminal node moves too, by up to dx + dv * sigma. That is a linearisation point, not a target: the terminal constraints still pull the solution back onto xf.
        for (int k = 0; k < nodes; k++)
        {
            int offset = k * stride;
            double time = Scvx6DofSolver.NodeTime(k, nodes, coastIntervals, sigma, coastSigma);
            reference[offset + r] += dx + dvx * time;
            reference[offset + r + 1] += dy + dvy * time;
            reference[offset + r + 2] += dz + dvz * time;
            reference[offset + v] += dvx;
            reference[offset + v + 1] += dvy;
            reference[offset + v + 2] += dvz;
            reference[offset + Dynamics6Dof.IM] += dm;
        }
        // KEEP THE END WITH A HERMITE (2026-12-06 review, #30). Over the burn the shift left is the cubic s(tau) = H00(tau) p0 + H10(tau) T dv, tau = (t - t_from) / T over the
        //  T s from the ignition node to the end: the whole shift p0 = dx + dv t_from and its rate dv at ignition, as the coast has them, and none of either at the end. The
        //  velocity takes s's own rate, so position and velocity stay one trajectory. The linear blend this replaced took w (dx + dv t) out of position but only w dv out
        //  of velocity, short of the position's rate by (dx + dv t) / T: every burn interval carried a position defect of about (dx + dv t) / N_burn, 1-6 m at the 20-90 m
        //  hand-over shifts, which the reseeded merit then priced as virtual control. What is left is a velocity defect, the acceleration s'' a thrust change would need
        //  (the controls are not shifted), and the cubic is the profile with the least of it.
        //  THE GAIN IS UNDER THE REFINED PRICING (5 m and 5 m/s alike; --cold-shift's sum of squares, 101 against 3400). Under the loose pricing on XScale, position on
        //  a km scale and velocity on about 100 m/s, moving the defect into velocity can price higher than the blend did; StepCold's keepEnd reseeds run there, on small shifts.
        if (keepEnd)
        {
            int from = Math.Clamp(coastIntervals, 0, nodes - 2);
            double tFrom = Scvx6DofSolver.NodeTime(from, nodes, coastIntervals, sigma, coastSigma);
            double span = Scvx6DofSolver.NodeTime(nodes - 1, nodes, coastIntervals, sigma, coastSigma) - tFrom;
            double px0 = dx + dvx * tFrom, py0 = dy + dvy * tFrom, pz0 = dz + dvz * tFrom;
            for (int k = from + 1; k < nodes; k++)
            {
                int offset = k * stride;
                double time = Scvx6DofSolver.NodeTime(k, nodes, coastIntervals, sigma, coastSigma);
                double tau = span > 0.0 ? Math.Clamp((time - tFrom) / span, 0.0, 1.0) : (double)(k - from) / (nodes - 1 - from);
                double t2 = tau * tau, t3 = t2 * tau;
                double h00 = 2.0 * t3 - 3.0 * t2 + 1.0, h10 = t3 - 2.0 * t2 + tau;
                // ds/dt = H00'(tau) p0 / T + H10'(tau) dv; 0 for a span of nothing, as the shift then has no time to change.
                double d00 = span > 0.0 ? (6.0 * t2 - 6.0 * tau) / span : 0.0, d10 = span > 0.0 ? 3.0 * t2 - 4.0 * tau + 1.0 : 0.0;
                double hT = span > 0.0 ? h10 * span : 0.0;
                // The first loop added the full shift (dx + dv t, dv); keep only s and its rate.
                reference[offset + r] += h00 * px0 + hT * dvx - (dx + dvx * time);
                reference[offset + r + 1] += h00 * py0 + hT * dvy - (dy + dvy * time);
                reference[offset + r + 2] += h00 * pz0 + hT * dvz - (dz + dvz * time);
                reference[offset + v] += d00 * px0 + d10 * dvx - dvx;
                reference[offset + v + 1] += d00 * py0 + d10 * dvy - dvy;
                reference[offset + v + 2] += d00 * pz0 + d10 * dvz - dvz;
            }
        }
        // Blend measured attitude and body-rate offsets over the first few nodes before overwriting node 0,
        // so interval 0 does not inherit a step discontinuity while the terminal node remains untouched.
        const int iq = Dynamics6Dof.IQ, iw = Dynamics6Dof.IW;
        double q0w = reference[iq], q0x = reference[iq + 1], q0y = reference[iq + 2], q0z = reference[iq + 3];
        double q0n = Math.Sqrt(q0w * q0w + q0x * q0x + q0y * q0y + q0z * q0z);
        double qow = observed[iq], qox = observed[iq + 1], qoy = observed[iq + 2], qoz = observed[iq + 3];
        double qon = Math.Sqrt(qow * qow + qox * qox + qoy * qoy + qoz * qoz);
        double dqx = 0.0, dqy = 0.0, dqz = 0.0, vNorm = 0.0, halfAngle = 0.0;
        if (q0n > 1e-12 && qon > 1e-12)
        {
            q0w /= q0n; q0x /= q0n; q0y /= q0n; q0z /= q0n;
            qow /= qon; qox /= qon; qoy /= qon; qoz /= qon;
            // Shortest-arc hemisphere alignment so a pure sign flip (q -> -q) produces zero rotation
            // and leaves branch alignment to AlignQuaternionBranch.
            double dot = q0w * qow + q0x * qox + q0y * qoy + q0z * qoz;
            if (dot < 0.0) { qow = -qow; qox = -qox; qoy = -qoy; qoz = -qoz; }
            double dqw = qow * q0w + qox * q0x + qoy * q0y + qoz * q0z;
            dqx = -qow * q0x + qox * q0w - qoy * q0z + qoz * q0y;
            dqy = -qow * q0y + qox * q0z + qoy * q0w - qoz * q0x;
            dqz = -qow * q0z - qox * q0y + qoy * q0x + qoz * q0w;
            vNorm = Math.Sqrt(dqx * dqx + dqy * dqy + dqz * dqz);
            halfAngle = Math.Atan2(vNorm, Math.Clamp(dqw, 0.0, 1.0));
        }

        double dwx = observed[iw] - reference[iw];
        double dwy = observed[iw + 1] - reference[iw + 1];
        double dwz = observed[iw + 2] - reference[iw + 2];

        int blendEnd = Math.Min(5, nodes - 1);
        for (int k = 1; k < blendEnd; k++)
        {
            double alpha = 1.0 - (double)k / blendEnd;
            int offset = k * stride;
            if (vNorm > 1e-12 && halfAngle > 1e-12)
            {
                double aHalf = alpha * halfAngle;
                double rw = Math.Cos(aHalf), rs = Math.Sin(aHalf) / vNorm;
                double rx = dqx * rs, ry = dqy * rs, rz = dqz * rs;
                double kw = reference[offset + iq], kx = reference[offset + iq + 1];
                double ky = reference[offset + iq + 2], kz = reference[offset + iq + 3];
                double nw = rw * kw - rx * kx - ry * ky - rz * kz;
                double nx = rw * kx + rx * kw + ry * kz - rz * ky;
                double ny = rw * ky - rx * kz + ry * kw + rz * kx;
                double nz = rw * kz + rx * ky - ry * kx + rz * kw;
                double nn = Math.Sqrt(nw * nw + nx * nx + ny * ny + nz * nz);
                if (nn > 1e-12)
                {
                    reference[offset + iq] = nw / nn;
                    reference[offset + iq + 1] = nx / nn;
                    reference[offset + iq + 2] = ny / nn;
                    reference[offset + iq + 3] = nz / nn;
                }
            }
            reference[offset + iw] += alpha * dwx;
            reference[offset + iw + 1] += alpha * dwy;
            reference[offset + iw + 2] += alpha * dwz;
        }

        observed[..stride].CopyTo(reference);
    }
}

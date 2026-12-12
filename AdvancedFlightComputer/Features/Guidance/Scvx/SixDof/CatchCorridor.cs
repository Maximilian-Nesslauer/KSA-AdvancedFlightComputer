namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

// THE CATCH CORRIDOR: the shape a touchdown plan aimed at a catch point keeps to, game-free so the offline checks build it as the game does.
//  A catch ends with the craft hanging between the catcher's structure (for chopsticks, two arms on a tower). A minimum-fuel plan left to itself
//  lights as late as it can and comes in on any line, which on 2026-11-28 flew a diagonal from the tower's side into the tower. The corridor
//  holds the plan to:
//   - a FUNNEL about the catch's vertical, narrow where the hull meets the structure and flaring above it (FunnelWall);
//   - an UPRIGHT WINDOW where the hull can reach the structure (UprightWindow);
//   - KEEP-OUT BOXES round the structure, grown by the craft's size, with the gap the craft is caught in left open (KeepOutBox);
//   - an approach SPEED ENVELOPE, the sink allowed at each height above the plan's floor (ApproachEnvelope);
//   - a FINAL-MASS FLOOR, so a corridor the propellant cannot pay for shows as slack rather than as a plan that flies dry.
//  Every family is linearised (where it needs it) so that its row is CONSERVATIVE wherever the step goes and EXACT at its own reference, and so
//  it is priced like the exact rows: its slack in both merits, its at-reference value in Scvx6DofSolver.SoftLimitCost. See Scvx6DofSolver.Iterate.
//  ONE EXCEPTION, THE KEEP-OUTS IN ATTITUDE (2026-12-06 review, B6): a hull point off the CoM moves with q, and n.R(q)p is neither convex nor concave in q,
//  so its row freezes the point's offset at the reference's attitude (Scvx6DofSubproblemScs.AssembleCatchOrthants: why not its slope, KeepOutBox.PointJacobianQ)
//  and is exact at the reference only. What a step's attitude puts inside a box past its row is charged in the ratio test's actual merit
//  (Scvx6DofSolver.KeepOutModelGap), not hidden behind the slack.
//  The PATTERN (which families, how many boxes) is fixed for a solver's life (Scvx6DofConfig.CatchLayout); the NUMBERS come with each dispatch
//  (CatchCorridorValues, through Ksa6DofInputs), so a carriage that moves changes only values and never rebuilds the solver.
//  Frame: the touchdown's site frame, +z up, its origin the catch point. Heights of the funnel are of the craft's FITTING above the catch point
//  (eta = z - z_f + EtaOffsetM for an upright craft), so the catcher's numbers do not depend on the craft.

/// <summary>Which corridor families the subproblem carries, and how many keep-out boxes: the pattern, fixed for the solver's life. Null on Scvx6DofConfig for a landing that is not a catch.</summary>
public sealed record CatchCorridorLayout(bool Funnel, bool Upright, bool Envelope, int Boxes, bool MassFloor)
{
    /// <summary>The funnel's slack price, per metre (normalised as the terminal miss is: FunnelWeight / PriceM).</summary>
    public double FunnelWeight { get; init; } = 1.0e5;
    /// <summary>The keep-out slack's price, per metre: lower than the funnel's, because at 1e5 SCS called the subproblem from a seed through the tower "unbounded" (--catch --backend scs, 2026-11-28; the dual infeasible to working precision, as AssembleObjective warns), and 3e4 still holds every plan out of the boxes.</summary>
    public double KeepOutWeight { get; init; } = 3.0e4;
    /// <summary>The length the funnel and keep-out prices are per, m (Ksa6DofSetup.TerminalMissPriceM's 250 m: a metre out of the corridor costs as much as a metre of terminal miss).</summary>
    public double PriceM { get; init; } = 250.0;
    /// <summary>The upright window's price per unit of the half-angle sine, about 440 per degree.</summary>
    public double UprightWeight { get; init; } = 5.0e4;
    /// <summary>The envelope's price, per (PriceMs) m/s of sink over it.</summary>
    public double EnvelopeWeight { get; init; } = 1.0e4;
    public double PriceMs { get; init; } = 100.0;
    /// <summary>The mass floor's price, per (PriceKg) kg under it: a tonne costs about what 10 m of terminal miss does.</summary>
    public double MassFloorWeight { get; init; } = 1.0e5;
    public double PriceKg { get; init; } = 25000.0;
    /// <summary>Whether the subproblem carries the approach band's slacks (ApproachBand): a property, not a parameter, so every layout built before it reads false.</summary>
    public bool Band { get; init; }
    /// <summary>
    /// The approach band's slack price, per PriceM of distance outside it per node: 0.4 a metre a node, about 80 kg of propellant on a 200 t booster. A pull onto the
    /// line, not a wall: at 1e3-1e4 two of six hand-overs off the line (--catch --band-only, 2026-12-12) did not converge, the plan bending the dynamics (gate 1.4-4x)
    /// to pay the band; at 1e2 all six converged (gate under 0.7x) and the crossing ones still came onto the line (worst under 300 m 66 -> 12, 76 -> 22, 58 -> 24 m).
    /// </summary>
    public double BandWeight { get; init; } = 1.0e2;

    /// <summary>Whether this layout adds anything to the problem.</summary>
    public bool Any => Funnel || Upright || Envelope || Boxes > 0 || MassFloor || Band;

    /// <summary>The layout of a set of values: what they carry, and the upright window's own price when they name one (CatchCorridorValues.UprightWeight).</summary>
    public static CatchCorridorLayout Of(CatchCorridorValues v)
    {
        var layout = new CatchCorridorLayout(v.Funnel != null, v.Upright != null, v.Envelope != null, v.Boxes.Length, v.MassFloorKg > 0.0) { Band = v.Band != null };
        return v.UprightWeight > 0.0 && double.IsFinite(v.UprightWeight) ? layout with { UprightWeight = v.UprightWeight } : layout;
    }

    /// <summary>Whether values fit this layout: the same families and box count. A mismatch writes the rows inactive.</summary>
    public bool Fits(CatchCorridorValues? v)
        => v != null && (v.Funnel != null) == Funnel && (v.Upright != null) == Upright && (v.Envelope != null) == Envelope
           && v.Boxes.Length == Boxes && (v.MassFloorKg > 0.0) == MassFloor && (v.Band != null) == Band;
}

/// <summary>
/// THE APPROACH BAND (2026-12-12): the CoM's horizontal distance across the catch's approach line, |n . (r - r_f)|, kept under HalfM + SlopePerM eta, eta the fitting's
/// height above the catch point. The line runs through the catch point along the open side; n is square to it, horizontal and unit. Soft: a slack per node, priced
/// (CatchCorridorLayout.BandWeight), with the entry's own excess allowed and fading as the funnel's is (Scvx6DofSubproblemScs.GlideSlopeAllowanceAt), so a hand-over
/// off the line pays to come back and is never refused. Linear in the state, so the rows are exact: no linearising.
///  WHY. The user, 2026-12-12: "the booster landing plan is still pretty wacky and agressive, seemed not to approach along the catch line". The 17:22 booster was handed
///  over 80 m north of the line moving 38 m/s south; the funnel is round about the catch's vertical and nothing in the touchdown plan prefers a side, so it swung 68 m south
///  and came in from the south-east, 17 deg of tilt and 0.91 throttle. The funnel stays as it was around the band (the user: keep it as is).
///  ON only for a catch from a glide (CatchAim.FromGlide, the booster's): bellyflop's catch falls on the tower side (CatchFallRules). Off, the rows are written with zero
///  coefficients, so the pattern (and the layout) does not change when the path is known.
/// </summary>
public sealed record ApproachBand(double Nx, double Ny, double HalfM, double SlopePerM, bool On)
{
    /// <summary>The half-width at fitting height eta, m (linear: the rows hold it exactly).</summary>
    public double Half(double eta) => HalfM + SlopePerM * eta;

    /// <summary>How far the CoM at horizontal offset (dx, dy) from the plan's end is outside the band at fitting height eta, m (negative inside).</summary>
    public double Excess(double dx, double dy, double eta) => Math.Abs(Nx * dx + Ny * dy) - Half(eta);
}

/// <summary>
/// The funnel's wall, the CoM's largest horizontal distance from the catch's vertical at fitting height eta: r0 + s0 eta + c max(0, eta - neck)^2 from 0 to
/// TopM, straight at its slope there above it (C1), and r0 + s0 eta below 0. Convex, so its tangent at any height lies under it everywhere: the linearised
/// set is inside the true one, and touches it at the reference.
/// </summary>
public sealed record FunnelWall(double R0, double S0, double C, double NeckM, double TopM)
{
    /// <summary>The wall from the catcher's numbers: the radius at the bottom and its slope, the neck, and the radius at the top. Null when it does not flare (c &lt; 0) or the numbers are unusable.</summary>
    public static FunnelWall? From(double r0, double s0, double neckM, double topM, double rTopM)
    {
        if (!(r0 > 0.0) || !(s0 >= 0.0) || !(neckM >= 0.0) || !(topM > neckM) || !double.IsFinite(rTopM))
            return null;
        double c = (rTopM - r0 - s0 * topM) / ((topM - neckM) * (topM - neckM));
        return c >= 0.0 && double.IsFinite(c) ? new FunnelWall(r0, s0, c, neckM, topM) : null;
    }

    /// <summary>The radius at fitting height eta, m.</summary>
    public double F(double eta)
    {
        if (eta <= 0.0)
            return R0 + S0 * eta;
        if (eta <= TopM)
        {
            double e = Math.Max(0.0, eta - NeckM);
            return R0 + S0 * eta + C * e * e;
        }
        return F(TopM) + Slope(TopM) * (eta - TopM);
    }

    /// <summary>The wall's slope dr/d(eta).</summary>
    public double Slope(double eta) => S0 + 2.0 * C * Math.Max(0.0, Math.Min(eta, TopM) - NeckM);

    /// <summary>The height the tangent is taken at for a reference at <paramref name="etaRef"/>: the reference, clamped to the curved part.</summary>
    public double TangentHeight(double etaRef) => Math.Clamp(etaRef, 0.0, TopM);

    /// <summary>The tangent at the reference <paramref name="etaRef"/>, evaluated at <paramref name="eta"/>: at or under F(eta) everywhere, equal at the reference.</summary>
    public double Tangent(double etaRef, double eta)
    {
        double eb = TangentHeight(etaRef);
        return F(eb) + Slope(eb) * (eta - eb);
    }

    /// <summary>The wall with every radius scaled by k (the standby's tightening); the open side's bulge scales with it (it is a share of the flare).</summary>
    public FunnelWall Scaled(double k) => this with { R0 = R0 * k, S0 = S0 * k, C = C * k };

    // ------------------------------------------------------------------ the open side (2026-12-12)
    //  THE FUNNEL OPENS ON THE CATCH'S OPEN SIDE. The user: off-axis toward the open side is fine, as long as the craft ends up in the right place. The 10:57 catch's
    //  flip threw the ship 20 m past the axis to the open side at 120 m, where the round funnel was 14 m; the plan braked to 8 m/s by 90 m to get back in, and the
    //  three-engine floor (about a hover) never let it speed up again: 10 s at 8-10 m/s.
    //  The wall is a circle whose centre moves toward the open side by the bulge d(eta) and whose radius grows by d(eta): the tower side's wall stays where it was,
    //  the open side's growth over the catch point's radius (f - r0) is (1 + 2 OpenK) times the tower side's. d = OpenK max(f(eta) - r0, 0), so it is convex, zero at the
    //  catch point (the catch's own bottom is unchanged), and its tangent lies under it: with the wall's and the bulge's tangents ||p - d_t u|| <= f_t + d_t gives
    //  ||p - d u|| <= ||p - d_t u|| + (d - d_t) <= f_t + d <= f + d, so the linearised set is still inside the true one.
    //  WHOLE GROWTH, NOT ONLY THE FLARE (2026-12-12, the user: "find a way to stop the constraint being so sticky. perhaps an extreme relaxation on the open side").
    //  The first form scaled only the flare above the neck: on the 11:45 catch (14 deg cone, flare 5) the open wall was still 29 m at 77 m, the flip's throw rode it
    //  at 31 m from 75 to 87 m, the plan braked at 0.92 to turn back and killed its sink, and the three-engine floor (about a hover) let it crawl 35 s from 70 m.
    //  Scaling the whole growth, a flare of 5 is 26 m on the open side at 20 m of fitting height, 52 m at 40 m and 133 m at 100 m (the tower side 5.8, 11 and 27 m).

    /// <summary>The open side's direction in the site frame, horizontal and unit (both 0 for none).</summary>
    public double OpenX { get; init; }
    public double OpenY { get; init; }
    /// <summary>The bulge's share of the flare (0: round, the funnel as declared).</summary>
    public double OpenK { get; init; }

    /// <summary>Whether the wall opens toward a side.</summary>
    public bool HasOpen => OpenK > 0.0 && (OpenX != 0.0 || OpenY != 0.0);

    /// <summary>The bulge d at fitting height eta, m: the centre's move toward the open side and the radius's growth.</summary>
    public double Bulge(double eta) => HasOpen ? OpenK * Math.Max(F(eta) - R0, 0.0) : 0.0;

    /// <summary>The bulge's slope dd/d(eta).</summary>
    public double BulgeSlope(double eta) => HasOpen && F(eta) > R0 ? OpenK * Slope(eta) : 0.0;

    /// <summary>
    /// How far the CoM at horizontal offset (<paramref name="dx"/>, <paramref name="dy"/>) from the plan's end, at fitting height <paramref name="eta"/>, is outside
    /// the wall, m (negative inside), with the wall widened by <paramref name="allowM"/>.
    /// </summary>
    public double Excess(double dx, double dy, double eta, double allowM = 0.0)
    {
        double d = Bulge(eta);
        double ex = dx - d * OpenX, ey = dy - d * OpenY;
        return Math.Sqrt(ex * ex + ey * ey) - (F(eta) + d) - allowM;
    }

    /// <summary>The wall's reach from the plan's end along the horizontal unit direction (<paramref name="ux"/>, <paramref name="uy"/>) at fitting height eta, m.</summary>
    public double ReachAlong(double ux, double uy, double eta)
    {
        double d = Bulge(eta), r = F(eta) + d;
        double cu = d * (OpenX * ux + OpenY * uy);
        double cc = d * d * (OpenX * OpenX + OpenY * OpenY);
        return cu + Math.Sqrt(Math.Max(cu * cu - cc + r * r, 0.0));
    }
}

/// <summary>
/// The tilt allowed where the hull can reach a keep-out box, in the half-angle sine ||(qx, qy)|| the tilt cone is in: rho_c up to HuM (CoM above the plan's
/// end), rising at SigmaR per metre above it. Convex (flat, then rising), and the hard tilt cone keeps the craft's own limit above the ramp, so the rising
/// branch's tangent is the row: conservative, and exact at the reference.
/// </summary>
public sealed record UprightWindow(double RhoC, double SigmaR, double HuM)
{
    /// <summary>The radius at height h above the plan's end.</summary>
    public double Rho(double h) => RhoC + SigmaR * Math.Max(0.0, h - HuM);

    /// <summary>The radius every unit quaternion meets (with room for the solver's tolerance): above the height that reaches it the row is written inactive.</summary>
    public const double AlwaysMetRadius = 1.05;

    /// <summary>The height above the plan's end from which the window is wider than any quaternion: the row is inactive above it.</summary>
    public double InactiveFromM => SigmaR > 0.0 ? HuM + (AlwaysMetRadius - RhoC) / SigmaR : double.PositiveInfinity;

    /// <summary>The tilt the window allows at height h, deg.</summary>
    public double TiltDeg(double h) => 2.0 * Math.Asin(Math.Clamp(Rho(h), 0.0, 1.0)) * 180.0 / Math.PI;
}

/// <summary>The approach's sink limit, sqrt(v_e^2 + 2 a_e (z - z_floor)), m/s, from the plan's hard floor: v_e at the floor, rising with the height above it. Exact and convex, no linearisation.</summary>
public sealed record ApproachEnvelope(double DecelMs2, double EndSpeedMs)
{
    public double SinkLimit(double zAboveFloor) => Math.Sqrt(Math.Max(EndSpeedMs * EndSpeedMs + 2.0 * DecelMs2 * zAboveFloor, 0.0));
}

/// <summary>
/// One keep-out box in the site frame, relative to the catch point, already grown by the craft's size and margin: a centre, three unit axes (along,
/// across, up; any orientation, so a leaning structure's boxes lean with it) and the six faces' half sizes (+along, -along, +across, -across, +up, -up).
/// A point is outside when its largest signed face distance d_j(p) = n_j.(p - c) - a_j is positive. Raw sizes are kept for the checks and the logs.
/// </summary>
public sealed class KeepOutBox
{
    public string Name { get; }
    public double[] Center { get; }
    public double[] Along { get; }
    public double[] Across { get; }
    public double[] Up { get; }
    /// <summary>The inflated half size of each face: +along, -along, +across, -across, +up, -up.</summary>
    public double[] FaceHalf { get; }
    /// <summary>The raw half sizes along, across and up, m, and the box's own margin.</summary>
    public double HalfAlong { get; }
    public double HalfAcross { get; }
    public double HalfUp { get; }
    public double MarginM { get; }

    /// <summary>
    /// The HULL POINT this box keeps out, m along the craft's thrust axis from its CoM (+ toward the nose; CatchCorridorBuilder.HullAxisPoints): the box is grown by
    /// the hull's radius and a clearance, and a node's point is its CoM plus this along its axis. 0 for the CoM, as a box grown for the whole hull has.
    /// </summary>
    public double AxisOffsetM { get; init; }

    /// <summary>
    /// A SLOT THAT REPEATS THE BOX BEFORE IT (CatchCorridorBuilder.Build's CoM-only fallback): it keeps the problem's pattern (HullAxisPoints' count of slots for
    /// every raw box) but is held and priced once, in its first slot. Its rows are written inactive and the merit skips it.
    ///  WHY (2026-12-06 review, B6/#32). The fallback wrote the same box into all four slots, so a metre inside it cost 4 x 120 = 480, above the funnel's 400 and
    ///  back near the 1e5 keep-out weight that SCS called unbounded on a seed through the tower (CatchCorridorLayout.KeepOutWeight).
    /// </summary>
    public bool Repeats { get; init; }

    /// <summary>This box as a repeat of itself, for the slots after its first (<see cref="Repeats"/>).</summary>
    public KeepOutBox AsRepeat()
        => new(Name, Center, Along, Across, Up, FaceHalf, HalfAlong, HalfAcross, HalfUp, MarginM) { AxisOffsetM = AxisOffsetM, Repeats = true };

    /// <summary>The position and quaternion's offsets in a state (Dynamics6Dof.IR, IQ), here so the pure checks build without the dynamics.</summary>
    private const int StateR = 0, StateQ = 6;

    /// <summary>The point this box keeps out for state <paramref name="x"/> at offset <paramref name="o"/>: the CoM plus AxisOffsetM along the thrust axis (body z through q).</summary>
    public void PointOf(ReadOnlySpan<double> x, int o, out double px, out double py, out double pz)
    {
        px = x[o + StateR];
        py = x[o + StateR + 1];
        pz = x[o + StateR + 2];
        if (AxisOffsetM == 0.0)
            return;
        double qw = x[o + StateQ], qx = x[o + StateQ + 1], qy = x[o + StateQ + 2], qz = x[o + StateQ + 3];
        double n = qw * qw + qx * qx + qy * qy + qz * qz;
        if (!(n > 1e-12))
        {
            pz += AxisOffsetM;
            return;
        }
        px += AxisOffsetM * 2.0 * (qx * qz + qw * qy) / n;
        py += AxisOffsetM * 2.0 * (qy * qz - qw * qx) / n;
        pz += AxisOffsetM * (1.0 - 2.0 * (qx * qx + qy * qy) / n);
    }

    /// <summary>
    /// d(PointOf)/dq for state <paramref name="x"/> at offset <paramref name="o"/>: <paramref name="jac"/>[4 * a + c] is the hull point's component a (x, y, z)
    /// by quaternion component c (w, x, y, z), the normalisation PointOf divides by included, so the slope is of the point the merit reads. Homogeneous of degree
    /// zero in q, so jac q = 0. All zero for the CoM (AxisOffsetM 0) or a degenerate q.
    /// NOT ON THE KEEP-OUT ROWS (2026-12-06): with it there the subproblem traded the upright window for keep-out room (Scvx6DofSubproblemScs.AssembleCatchOrthants: why).
    /// Kept, with its check (--catch), for when the upright window's price against it is decided.
    /// </summary>
    public void PointJacobianQ(ReadOnlySpan<double> x, int o, Span<double> jac)
    {
        jac[..12].Clear();
        if (AxisOffsetM == 0.0)
            return;
        double qw = x[o + StateQ], qx = x[o + StateQ + 1], qy = x[o + StateQ + 2], qz = x[o + StateQ + 3];
        double n = qw * qw + qx * qx + qy * qy + qz * qz;
        if (!(n > 1e-12))
            return;
        double a = AxisOffsetM;
        // f / n with f the unnormalised point: d(f/n)/dq_c = (df/dq_c) / n - f 2 q_c / n^2.
        double fx = 2.0 * (qx * qz + qw * qy), fy = 2.0 * (qy * qz - qw * qx), fz = 2.0 * (qx * qx + qy * qy);
        ReadOnlySpan<double> q = [qw, qx, qy, qz];
        ReadOnlySpan<double> dfx = [2.0 * qy, 2.0 * qz, 2.0 * qw, 2.0 * qx];
        ReadOnlySpan<double> dfy = [-2.0 * qx, -2.0 * qw, 2.0 * qz, 2.0 * qy];
        ReadOnlySpan<double> dfz = [0.0, 4.0 * qx, 4.0 * qy, 0.0];
        for (int c = 0; c < 4; c++)
        {
            double dn = 2.0 * q[c] / (n * n);
            jac[c] = a * (dfx[c] / n - fx * dn);
            jac[4 + c] = a * (dfy[c] / n - fy * dn);
            jac[8 + c] = -a * (dfz[c] / n - fz * dn);
        }
    }

    /// <summary>The clearance of this box's hull point for state <paramref name="x"/> at offset <paramref name="o"/>, m (PointClearance at PointOf).</summary>
    public double ClearanceOf(ReadOnlySpan<double> x, int o)
    {
        PointOf(x, o, out double px, out double py, out double pz);
        return PointClearance(px, py, pz);
    }

    public KeepOutBox(string name, double[] center, double[] along, double[] across, double[] up, double[] faceHalf,
                      double halfAlong, double halfAcross, double halfUp, double marginM)
    {
        Name = name;
        Center = center;
        Along = along;
        Across = across;
        Up = up;
        FaceHalf = faceHalf;
        HalfAlong = halfAlong;
        HalfAcross = halfAcross;
        HalfUp = halfUp;
        MarginM = marginM;
    }

    /// <summary>Face j's outward normal's component i.</summary>
    public double Normal(int j, int i)
    {
        double[] axis = (j >> 1) switch { 0 => Along, 1 => Across, _ => Up };
        return (j & 1) == 0 ? axis[i] : -axis[i];
    }

    /// <summary>The signed distance of (x, y, z) outside face j, m: positive outside the face's half-space.</summary>
    public double Distance(int j, double x, double y, double z)
        => Normal(j, 0) * (x - Center[0]) + Normal(j, 1) * (y - Center[1]) + Normal(j, 2) * (z - Center[2]) - FaceHalf[j];

    /// <summary>The largest signed face distance of an UPRIGHT craft whose CoM is at (x, y, z): its hull point (AxisOffsetM above) outside the box, negative by the depth inside it.</summary>
    public double Clearance(double x, double y, double z) => PointClearance(x, y, z + AxisOffsetM);

    /// <summary>The largest signed face distance of the point (x, y, z) itself: positive outside the box, negative by the depth inside it.</summary>
    public double PointClearance(double x, double y, double z)
    {
        double best = double.NegativeInfinity;
        for (int j = 0; j < 6; j++)
            best = Math.Max(best, Distance(j, x, y, z));
        return best;
    }

    /// <summary>The height of the inflated box's highest corner, site frame.</summary>
    public double TopZ
    {
        get
        {
            double z = Center[2];
            z += Math.Max(Along[2] * FaceHalf[0], -Along[2] * FaceHalf[1]);
            z += Math.Max(Across[2] * FaceHalf[2], -Across[2] * FaceHalf[3]);
            z += Math.Max(Up[2] * FaceHalf[4], -Up[2] * FaceHalf[5]);
            return z;
        }
    }

    /// <summary>
    /// The face an interval keeps to: the one the reference segment clears best, score_j = min(d_j(a), d_j(b)) maximised. The previous iteration's face
    /// is kept only while its score is still at least <paramref name="keepAtLeast"/> (its row then costs nothing at the reference), so the row's value at
    /// zero step never exceeds what the argmax gives and the predicted reduction cannot go negative on it.
    /// </summary>
    public int ChooseFace(double ax, double ay, double az, double bx, double by, double bz, int previous, double keepAtLeast, out double score)
    {
        int best = 0;
        score = double.NegativeInfinity;
        for (int j = 0; j < 6; j++)
        {
            double s = Math.Min(Distance(j, ax, ay, az), Distance(j, bx, by, bz));
            if (s > score)
            {
                score = s;
                best = j;
            }
        }
        if (previous >= 0 && previous < 6)
        {
            double kept = Math.Min(Distance(previous, ax, ay, az), Distance(previous, bx, by, bz));
            if (kept >= keepAtLeast)
            {
                score = kept;
                return previous;
            }
        }
        return best;
    }

    /// <summary>The interval's clearance: the best face's min over both ends (an interval of one node passes it twice).</summary>
    public double IntervalClearance(double ax, double ay, double az, double bx, double by, double bz)
    {
        double best = double.NegativeInfinity;
        for (int j = 0; j < 6; j++)
            best = Math.Max(best, Math.Min(Distance(j, ax, ay, az), Distance(j, bx, by, bz)));
        return best;
    }
}

/// <summary>
/// The corridor's numbers for one dispatch, immutable: what the solve reads once (Ksa6DofInputs.Catch). Tightened for the standby (Tighten = 1) or as flown
/// (0); the loose versions are kept so the margin metrics can say how much of the tightening a plan used (Scvx6DofSolver.CatchExcessOf).
/// </summary>
public sealed class CatchCorridorValues
{
    /// <summary>The funnel's wall as the rows use it, or null for none.</summary>
    public FunnelWall? Funnel { get; init; }
    /// <summary>The wall before the standby's tightening.</summary>
    public FunnelWall? FunnelLoose { get; init; }
    /// <summary>The fitting's height above the catch point less the CoM's above the plan's end, for an upright craft: eta = z - z_f + this (CatchAimRules.ApproachClearanceM).</summary>
    public double EtaOffsetM { get; init; } = 0.3;
    public UprightWindow? Upright { get; init; }
    public UprightWindow? UprightLoose { get; init; }
    public ApproachEnvelope? Envelope { get; init; }
    public ApproachEnvelope? EnvelopeLoose { get; init; }
    public KeepOutBox[] Boxes { get; init; } = [];
    /// <summary>The standby's extra clearance from every box, m (1 m at Tighten 1).</summary>
    public double KeepOutDeltaM { get; init; }
    /// <summary>The plan's last node keeps at least this mass, kg; 0 for no floor.</summary>
    public double MassFloorKg { get; init; }
    /// <summary>0 as flown, 1 for the standby's tightened corridor.</summary>
    public double Tighten { get; init; }

    /// <summary>
    /// The upright window held at the lower end of each node's interval (Scvx6DofSubproblemScs.UprightLowNode, Scvx6DofSolver.CatchCorridorCost and CatchExcessOf),
    /// not at the node's own height: a node above the knee whose next is under it gets the flat window, so the chord between them keeps to it too. Touchdown guidance's
    /// corridor (GuidanceWindow.CatchCorridorNow, the corridor as flown); false for the standby's, whose hand-over rule reads its margin as it did.
    ///  WHY (2026-11-29 review, --catch-flown). Held at their own heights, the two nodes either side of the knee (Hu, where the window stops widening) let the chord
    ///  between them tilt where the window does not: the catch plans flown from a probe's passed 61-64 m over the catch tilted 5.4-6.0 deg against its 3. On the
    ///  standby the same rule cost its early plans from 2 km their propellant margin, and the hand-over rule came due there (CatchMargin, PROPELLANT) on two of the
    ///  three tracks, where it had come due at 724 m and not at all.
    /// </summary>
    public bool UprightAtIntervalLow { get; init; }

    /// <summary>
    /// The upright window is a PRICE, not a limit (CatchCorridorSpec.UprightSoft): the standby does not tighten it and the hand-over's margin reading leaves it out
    /// (Scvx6DofSolver.CatchExcessOf), since a plan that pays to lean a degree in the last metres has used no corridor margin.
    /// </summary>
    public bool UprightSoft { get; init; }

    /// <summary>The upright window's price per unit of the half-angle sine per node, in place of CatchCorridorLayout's own; NaN for that one.</summary>
    public double UprightWeight { get; init; } = double.NaN;

    /// <summary>The approach band, or null without an open side (it is there, off, for a catch that does not come from a glide).</summary>
    public ApproachBand? Band { get; init; }

    /// <summary>Every number finite, so nothing poisons the native solver.</summary>
    public bool IsUsable
    {
        get
        {
            static bool Finite(params double[] v) => v.All(double.IsFinite);
            if (Funnel is { } f && !Finite(f.R0, f.S0, f.C, f.NeckM, f.TopM)) return false;
            if (Upright is { } u && !Finite(u.RhoC, u.SigmaR, u.HuM)) return false;
            if (Envelope is { } e && !Finite(e.DecelMs2, e.EndSpeedMs)) return false;
            if (Band is { } bd && !Finite(bd.Nx, bd.Ny, bd.HalfM, bd.SlopePerM)) return false;
            foreach (KeepOutBox b in Boxes)
                if (!Finite(b.Center) || !Finite(b.Along) || !Finite(b.Across) || !Finite(b.Up) || !Finite(b.FaceHalf)) return false;
            return Finite(EtaOffsetM, KeepOutDeltaM, MassFloorKg, Tighten);
        }
    }
}

/// <summary>A keep-out box as the catcher declares it, raw, in the site frame relative to the catch point: centre, unit along and up axes (across = up x along), half sizes and margin.</summary>
public sealed record CatchSiteBox(string Name, double[] Center, double[] Along, double[] Up, double HalfAlong, double HalfAcross, double HalfUp, double MarginM)
{
    public double[] Across => CatchCorridorBuilder.Cross(Up, Along);

    /// <summary>Air to keep out of on the approach, not structure: it may lean out over the catch well above it (CatchCorridorBuilder.ApproachCheckAboveM), and a wave-off does not count it.</summary>
    public bool ApproachOnly { get; init; }
}

/// <summary>The catcher's corridor numbers in the site frame: what the catch point file declares, placed where the catch stands now. NaN or 0 leaves a family out.</summary>
public sealed record CatchCorridorSpec
{
    public double FunnelR0 { get; init; } = double.NaN;
    public double FunnelS0 { get; init; } = double.NaN;
    public double FunnelNeckM { get; init; }
    public double FunnelTopM { get; init; } = double.NaN;
    public double FunnelRTopM { get; init; } = double.NaN;
    /// <summary>The catch's open side in the site frame, horizontal (NaN: none), and how much more the funnel flares on that side than on the tower's (1: round). FunnelWall.OpenK.</summary>
    public double FunnelOpenX { get; init; } = double.NaN;
    public double FunnelOpenY { get; init; } = double.NaN;
    public double FunnelOpenFlare { get; init; } = 1.0;
    /// <summary>The catcher's tolerance on the catch point's place along the open side and across it while the hull is in the band above the catch point (NaN: none).</summary>
    public double CaptureAlongM { get; init; } = double.NaN;
    public double CaptureAcrossM { get; init; } = double.NaN;
    public double CaptureBandBottomM { get; init; } = double.NaN;
    public double CaptureBandTopM { get; init; } = double.NaN;
    public double UprightTiltDeg { get; init; } = double.NaN;
    public double UprightAboveM { get; init; }
    public double UprightRampM { get; init; } = 30.0;
    /// <summary>
    /// The upright window is a soft price on the tilt (AFC's own late tilt price, CatchAimRules.WithLateTilt), not the catcher's statement of where the hull can reach
    /// a box: it does not shrink the boxes' growth (InflatedFaces grows them by the craft's own tilt limit), the standby does not tighten it, and the hand-over's
    /// margin reading leaves it out (CatchCorridorValues.UprightSoft).
    /// </summary>
    public bool UprightSoft { get; init; }
    /// <summary>The upright window's price per unit of the half-angle sine per node (CatchCorridorLayout.UprightWeight); NaN for the layout's own.</summary>
    public double UprightWeight { get; init; } = double.NaN;
    public double ApproachDecelMs2 { get; init; }
    public double ApproachEndSpeedMs { get; init; } = 1.0;
    /// <summary>Whether the approach band is on (ApproachBand): a catch from a glide. The band itself is built whenever the open side is known.</summary>
    public bool ApproachBand { get; init; }
    public CatchSiteBox[] Boxes { get; init; } = [];

    public bool HasFunnel => double.IsFinite(FunnelR0) && double.IsFinite(FunnelS0) && double.IsFinite(FunnelTopM) && double.IsFinite(FunnelRTopM);
    public bool HasCapture => double.IsFinite(CaptureAlongM) && double.IsFinite(CaptureAcrossM) && double.IsFinite(CaptureBandBottomM) && double.IsFinite(CaptureBandTopM);
}

/// <summary>The craft's hull for the corridor: a cylinder of RadiusM about the thrust axis from LDownM under the CoM to LUpM over it, and its fitting's height above the CoM, m.</summary>
public readonly record struct CatchHull(double LDownM, double LUpM, double RadiusM, double FittingAboveComM)
{
    /// <summary>
    /// The hull's own reach off the axis at each of CatchCorridorBuilder.HullAxisPoints, m (CatchCorridorBuilder.PointRadii from the measured sections); null for
    /// RadiusM at every point. RadiusM is the farthest anything reaches anywhere on the craft (flaps included); a point's box grows by what the hull reaches there.
    /// </summary>
    public double[]? PointRadiiM { get; init; }

    /// <summary>The reach at hull point <paramref name="i"/>: its own when measured, else RadiusM.</summary>
    public double RadiusAt(int i) => PointRadiiM != null && i >= 0 && i < PointRadiiM.Length && double.IsFinite(PointRadiiM[i]) && PointRadiiM[i] > 0.0
        ? PointRadiiM[i] : Math.Max(RadiusM, 0.0);
}

/// <summary>One collider seen along the thrust axis: its span from LowM to HighM above the CoM (negative under it) and how far it reaches off the axis, m.</summary>
public readonly record struct HullSection(double LowM, double HighM, double ReachM);

/// <summary>Builds the corridor's values from the catcher's spec, the craft's hull and the plan's end, and says what it had to change.</summary>
public static class CatchCorridorBuilder
{
    /// <summary>What the standby's tightening takes: of the funnel's radius, of the envelope's deceleration, off the upright tilt (deg), and the clearance it adds to every box (m).</summary>
    public const double TightenFunnelShare = 0.2, TightenDecelShare = 0.15, TightenUprightDeg = 0.5, TightenKeepOutM = 1.0;

    /// <summary>A lateral face is one whose normal is within this of horizontal, deg.</summary>
    public const double LateralFaceDeg = 10.0;

    /// <summary>A hull point's box is grown by the hull's radius and this, m (HullAxisPoints).</summary>
    public const double HullClearanceM = 1.0;

    /// <summary>The descent the hull points' boxes are checked against, m: the CoM on the catch's vertical, upright, from the plan's end to this far above it.</summary>
    public const double CorridorCheckAboveM = 300.0;

    /// <summary>
    /// The same for an approach-only box (CatchSiteBox.ApproachOnly), m: the last metres over the arms, where the craft is upright on the vertical. Above them such a box may
    /// close the vertical: it is there to have the craft come in from outside it and back onto the vertical under it.
    /// </summary>
    public const double ApproachCheckAboveM = 40.0;

    /// <summary>
    /// The points along the hull's axis the keep-outs hold, m from the CoM (+ toward the nose): the engine base, the CoM, the tank top and the nose. The tank top is
    /// taken halfway from the CoM to the nose (the hull measurement has no tank of its own).
    /// </summary>
    public static double[] HullAxisPoints(CatchHull hull)
        => [-Math.Max(hull.LDownM, 0.0), 0.0, 0.5 * Math.Max(hull.LUpM, 0.0), Math.Max(hull.LUpM, 0.0)];

    /// <summary>
    /// Each hull point's reach off the axis (CatchHull.PointRadiiM): the farthest reach of the sections that span the point to within HullClearanceM along the axis;
    /// NaN where none does (the point then takes the hull's overall radius).
    /// </summary>
    public static double[] PointRadii(CatchHull hull, IReadOnlyList<HullSection> sections)
    {
        double[] points = HullAxisPoints(hull);
        var radii = new double[points.Length];
        for (int i = 0; i < points.Length; i++)
        {
            double r = double.NaN;
            foreach (HullSection s in sections)
                if (double.IsFinite(s.ReachM) && s.LowM - HullClearanceM <= points[i] && points[i] <= s.HighM + HullClearanceM)
                    r = double.IsNaN(r) ? s.ReachM : Math.Max(r, s.ReachM);
            radii[i] = r;
        }
        return radii;
    }

    /// <summary>The name of a hull point, for the logs.</summary>
    public static string HullPointName(int i) => i switch { 0 => "ENGINE BASE", 1 => "COM", 2 => "TANK TOP", 3 => "NOSE", _ => "POINT " + i };

    /// <summary>
    /// One box per hull point (HullAxisPoints): the raw box grown by the hull's reach at that point (CatchHull.RadiusAt) and HullClearanceM on its lateral faces,
    /// and by the clearance and that reach's rise at <paramref name="tiltDeg"/> on its top and bottom. Null when a point's box would close the corridor: the CoM on the catch's vertical, upright, from
    /// <paramref name="zf"/> to CorridorCheckAboveM above it (ApproachCheckAboveM for an approach-only box), puts that point inside it (<paramref name="closedBy"/> says where).
    /// </summary>
    public static KeepOutBox[]? HullPointBoxes(CatchSiteBox raw, CatchHull hull, double tiltDeg, double zf, out string closedBy)
    {
        closedBy = "";
        double[] points = HullAxisPoints(hull);
        double[][] axes = [raw.Along, raw.Across, raw.Up];
        double[] half = [raw.HalfAlong, raw.HalfAcross, raw.HalfUp];
        double sinTilt = Math.Sin(Math.Clamp(double.IsFinite(tiltDeg) ? tiltDeg : 90.0, 0.0, 90.0) * Math.PI / 180.0);
        double checkTo = zf + (raw.ApproachOnly ? ApproachCheckAboveM : CorridorCheckAboveM);
        var boxes = new KeepOutBox[points.Length];
        for (int i = 0; i < points.Length; i++)
        {
            // The hull's own reach at this point, not the craft's farthest reach anywhere (2026-11-30: the flaps' and the bounds' corners grew every point 8.5 m).
            double r = hull.RadiusAt(i);
            double vertical = HullClearanceM + r * sinTilt;
            var faces = new double[6];
            for (int j = 0; j < 6; j++)
            {
                double nz = ((j & 1) == 0 ? 1.0 : -1.0) * axes[j >> 1][2];
                bool lateral = Math.Asin(Math.Clamp(Math.Abs(nz), 0.0, 1.0)) * 180.0 / Math.PI <= LateralFaceDeg;
                faces[j] = half[j >> 1] + (lateral ? r + HullClearanceM : vertical);
            }
            boxes[i] = new KeepOutBox(raw.Name, raw.Center, raw.Along, raw.Across, raw.Up, faces, raw.HalfAlong, raw.HalfAcross, raw.HalfUp, raw.MarginM)
            {
                AxisOffsetM = points[i],
            };
            for (double z = zf; z <= checkTo; z += 0.5)
                if (boxes[i].Clearance(0.0, 0.0, z) < 0.0)
                {
                    closedBy = FormattableString.Invariant($"THE {HullPointName(i)} INSIDE IT WITH THE COM {z - zf:F1} m ABOVE THE PLAN'S END");
                    return null;
                }
        }
        return boxes;
    }

    /// <summary>The wall opened toward the spec's open side (FunnelWall.OpenK): a flare of N on that side is a bulge of (N - 1) / 2 of it. The wall as it was for none.</summary>
    public static FunnelWall? WithOpenSide(FunnelWall? wall, CatchCorridorSpec spec)
    {
        if (wall == null || !(spec.FunnelOpenFlare > 1.0) || !double.IsFinite(spec.FunnelOpenFlare))
            return wall;
        double l = Math.Sqrt(spec.FunnelOpenX * spec.FunnelOpenX + spec.FunnelOpenY * spec.FunnelOpenY);
        if (!(l > 0.1))
            return wall;
        return wall with { OpenX = spec.FunnelOpenX / l, OpenY = spec.FunnelOpenY / l, OpenK = 0.5 * (spec.FunnelOpenFlare - 1.0) };
    }

    /// <summary>The approach band's half-width at the catch point, m, and its growth per metre of height: 10 m at 100 m, 26 m at 300 m, 80 m at 1000 m.</summary>
    public const double BandHalfM = 3.0;
    public const double BandSlopePerM = 0.077;

    /// <summary>The approach band along the spec's open side (ApproachBand), on as the spec says; null with no open side.</summary>
    public static ApproachBand? BandOf(CatchCorridorSpec spec)
    {
        double l = Math.Sqrt(spec.FunnelOpenX * spec.FunnelOpenX + spec.FunnelOpenY * spec.FunnelOpenY);
        if (!(l > 0.1) || !double.IsFinite(l))
            return null;
        return new ApproachBand(-spec.FunnelOpenY / l, spec.FunnelOpenX / l, BandHalfM, BandSlopePerM, spec.ApproachBand);
    }

    /// <summary>A capped face stays this far outside the funnel, m.</summary>
    public const double CapClearanceM = 0.25;

    /// <summary>The pins' allowance beyond the funnel and their tilt offset inside the capture box, m.</summary>
    public const double CaptureAllowanceM = 0.75;

    /// <summary>The height below which the upright window holds when no box says, m above the plan's end.</summary>
    public const double DefaultUprightBelowM = 40.0;

    public static double[] Cross(double[] a, double[] b)
        => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

    public static double[] Unit(double[] a)
    {
        double l = Math.Sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        return l > 1e-12 ? [a[0] / l, a[1] / l, a[2] / l] : [double.NaN, double.NaN, double.NaN];
    }

    /// <summary>
    /// The hull's reach past its CoM toward a face whose outward normal is <paramref name="betaDeg"/> from horizontal (lateral faces) or the vertical faces,
    /// over every tilt the craft may fly (up to <paramref name="craftTiltDeg"/>), m. Top face: what reaches DOWN (the tail upright, the nose past 90 deg);
    /// bottom face: what reaches UP.
    /// </summary>
    public static double VerticalReach(double towardM, double awayM, double radiusM, double craftTiltDeg)
    {
        double best = 0.0;
        double max = Math.Clamp(craftTiltDeg, 0.0, 180.0);
        for (int i = 0; i <= 180; i++)
        {
            double th = max * i / 180.0 * Math.PI / 180.0;
            double c = Math.Cos(th), s = Math.Sin(th);
            best = Math.Max(best, Math.Max(towardM * c, -awayM * c) + radiusM * s);
        }
        return best;
    }

    /// <summary>
    /// The inflated half size of each face of a raw box (+along, -along, +across, -across, +up, -up), before the cap: lateral faces by R + L_max sin(theta_c + beta) + margin
    /// (the upright window holds the tilt where they matter), top and bottom faces by the hull's vertical reach at any tilt the craft may fly plus the margin.
    /// </summary>
    public static double[] InflatedFaces(CatchSiteBox box, CatchHull hull, double uprightTiltDeg, double craftTiltDeg)
    {
        double[] across = box.Across;
        double[][] axes = [box.Along, across, box.Up];
        double[] raw = [box.HalfAlong, box.HalfAcross, box.HalfUp];
        double lMax = Math.Max(hull.LDownM, hull.LUpM);
        double theta = double.IsFinite(uprightTiltDeg) ? uprightTiltDeg : craftTiltDeg;
        var faces = new double[6];
        for (int j = 0; j < 6; j++)
        {
            double nz = ((j & 1) == 0 ? 1.0 : -1.0) * axes[j >> 1][2];
            double betaDeg = Math.Asin(Math.Clamp(Math.Abs(nz), 0.0, 1.0)) * 180.0 / Math.PI;
            double a = raw[j >> 1];
            if (betaDeg <= LateralFaceDeg)
                faces[j] = a + hull.RadiusM + lMax * Math.Sin(Math.Min(theta + betaDeg, 90.0) * Math.PI / 180.0) + box.MarginM;
            else if (nz > 0.0)
                faces[j] = a + VerticalReach(hull.LDownM, hull.LUpM, hull.RadiusM, craftTiltDeg) + box.MarginM;   // the top: the tail from above
            else
                faces[j] = a + VerticalReach(hull.LUpM, hull.LDownM, hull.RadiusM, craftTiltDeg) + box.MarginM;   // the bottom: the nose from below
        }
        return faces;
    }

    /// <summary>
    /// The funnel's wall after the capture check: with the hull in the catcher's band, the pins must sit inside its capture box. The fitting is at eta_band when
    /// the tail reaches the band's top; there the wall plus the pins' tilt offset (|fitting above CoM| sin theta_c) plus CaptureAllowanceM must be inside the
    /// smaller capture half-width. When it is not, r0 and s0 are scaled down (c follows, still flaring) until it is. Returns the scale (1 when it held).
    ///  NOT APPLIED BY <see cref="Build"/> since 2026-11-29: the funnel is the catcher's as declared. Narrowed to the capture box (about 1.6 m at the catch point for
    ///  KSAStarship's 2 m funnel) it was a wall the plans rode down, 1.4-1.5 m off the axis at pins 10-5 m, and with the arms wide (10.5 m and more) the grown boxes
    ///  leave the room a wider funnel needs (Scvx --catch-approach, c2). The check is kept as the measure of how far a funnel reaches past the capture box.
    /// </summary>
    public static FunnelWall? CaptureChecked(CatchCorridorSpec spec, CatchHull hull, out double scale, out double etaBand)
    {
        scale = 1.0;
        etaBand = double.NaN;
        if (!spec.HasFunnel)
            return null;
        FunnelWall? wall = FunnelWall.From(spec.FunnelR0, spec.FunnelS0, spec.FunnelNeckM, spec.FunnelTopM, spec.FunnelRTopM);
        if (wall == null || !spec.HasCapture)
            return wall;
        double belowFitting = hull.LDownM + hull.FittingAboveComM;
        etaBand = spec.CaptureBandTopM + Math.Max(belowFitting, 0.0);
        double tilt = double.IsFinite(spec.UprightTiltDeg) ? spec.UprightTiltDeg : 0.0;
        double limit = Math.Min(spec.CaptureAlongM, spec.CaptureAcrossM) - Math.Abs(hull.FittingAboveComM) * Math.Sin(tilt * Math.PI / 180.0) - CaptureAllowanceM;
        double eb = etaBand;
        double Width(double k) => FunnelWall.From(spec.FunnelR0 * k, spec.FunnelS0 * k, spec.FunnelNeckM, spec.FunnelTopM, spec.FunnelRTopM)?.F(eb) ?? double.PositiveInfinity;
        if (Width(1.0) <= limit)
            return wall;
        double lo = 0.02, hi = 1.0;
        if (Width(lo) > limit)
        {
            scale = lo;
            return FunnelWall.From(spec.FunnelR0 * lo, spec.FunnelS0 * lo, spec.FunnelNeckM, spec.FunnelTopM, spec.FunnelRTopM);
        }
        for (int i = 0; i < 50; i++)
        {
            double mid = 0.5 * (lo + hi);
            if (Width(mid) <= limit) lo = mid; else hi = mid;
        }
        scale = lo;
        return FunnelWall.From(spec.FunnelR0 * lo, spec.FunnelS0 * lo, spec.FunnelNeckM, spec.FunnelTopM, spec.FunnelRTopM);
    }

    /// <summary>
    /// The values for one dispatch. <paramref name="zf"/> is the plan's end (the CoM's height in the site frame, so z above the catch point; negative under it),
    /// <paramref name="craftTiltDeg"/> the plan's own tilt limit, <paramref name="tighten"/> 1 for the standby, 0 as flown, <paramref name="massFloorKg"/> the last
    /// node's least mass (0 for none). <paramref name="notes"/> gets what was changed: a capped box. The funnel is the declared one (not narrowed to the capture
    /// box: <see cref="CaptureChecked"/>).
    /// </summary>
    /// <param name="uprightAtIntervalLow">CatchCorridorValues.UprightAtIntervalLow: touchdown guidance's corridor, not the standby's.</param>
    public static CatchCorridorValues Build(CatchCorridorSpec spec, CatchHull hull, double zf, double craftTiltDeg, double tighten, double massFloorKg,
                                            List<string>? notes = null, double etaOffsetM = 0.3, bool uprightAtIntervalLow = false)
    {
        tighten = Math.Clamp(tighten, 0.0, 1.0);
        FunnelWall? loose = spec.HasFunnel ? FunnelWall.From(spec.FunnelR0, spec.FunnelS0, spec.FunnelNeckM, spec.FunnelTopM, spec.FunnelRTopM) : null;
        loose = WithOpenSide(loose, spec);
        double uprightDeg = spec.UprightTiltDeg;
        // A soft window (a price on the tilt) says nothing of where the hull can reach a box: the boxes grow by the craft's own tilt limit.
        double growDeg = spec.UprightSoft ? double.NaN : uprightDeg;

        // THE BOXES, STRICT (2026-11-30): each raw box kept out at every hull point along the axis (HullPointBoxes), grown by the hull's radius and a clearance, no cap.
        //  WHY (the 11:27 catch). Grown for the whole hull and then capped so the CoM's gap stayed open ("GROWN 6.8 m TOWARD THE CATCH, NOT 40.2 m"), the tower's box
        //  kept the CoM out alone, and a 9 m hull 50 m tall could pass through the tower. A box whose hull points would close the corridor (the CoM on the catch's
        //  vertical puts a point inside it) keeps the old treatment, grown and capped for the CoM, so a catch is never made impossible; the log says which.
        //  Every raw box gives HullAxisPoints' count of boxes either way (the old treatment repeats its one box), so the pattern does not change with the plan's end.
        //  THE REPEATS ARE HELD ONCE (2026-12-06 review, #32): the slots after the first carry KeepOutBox.Repeats, so their rows go inactive and the box is priced at 1x, not 4x.
        int perBox = HullAxisPoints(hull).Length;
        var boxes = new KeepOutBox[spec.Boxes.Length * perBox];
        for (int b = 0; b < spec.Boxes.Length; b++)
        {
            CatchSiteBox raw = spec.Boxes[b];
            KeepOutBox[]? strict = HullPointBoxes(raw, hull, growDeg, zf, out string closedBy);
            if (strict != null)
            {
                notes?.Add(FormattableString.Invariant(
                    $"{raw.Name.ToUpperInvariant()}: KEPT OUT AT {perBox} HULL POINTS ({string.Join(", ", HullAxisPoints(hull).Select(p => p.ToString("+0.0;-0.0", System.Globalization.CultureInfo.InvariantCulture)))} m ALONG THE AXIS), GROWN {string.Join(", ", Enumerable.Range(0, perBox).Select(i => (hull.RadiusAt(i) + HullClearanceM).ToString("F1", System.Globalization.CultureInfo.InvariantCulture)))} m"));
                Array.Copy(strict, 0, boxes, b * perBox, perBox);
                continue;
            }
            var capNotes = new List<string>();
            double[] across = raw.Across;
            double[] faces = InflatedFaces(raw, hull, growDeg, craftTiltDeg);
            var box = new KeepOutBox(raw.Name, raw.Center, raw.Along, across, raw.Up, faces, raw.HalfAlong, raw.HalfAcross, raw.HalfUp, raw.MarginM);
            double etaTop = box.TopZ - zf + etaOffsetM;
            double keep = (loose?.F(Math.Max(etaTop, 0.0)) ?? 0.0) + CapClearanceM;
            double[] rawHalf = [raw.HalfAlong, raw.HalfAlong, raw.HalfAcross, raw.HalfAcross, raw.HalfUp, raw.HalfUp];
            for (int j = 0; j < 6; j++)
            {
                double nz = box.Normal(j, 2);
                if (Math.Asin(Math.Clamp(Math.Abs(nz), 0.0, 1.0)) * 180.0 / Math.PI > LateralFaceDeg)
                    continue;
                // The catch's vertical at the box's centre height, as seen from this face: positive outside it.
                double axisOut = -(box.Normal(j, 0) * raw.Center[0] + box.Normal(j, 1) * raw.Center[1]);
                if (axisOut - rawHalf[j] <= 0.0)
                    continue;
                double cap = axisOut - keep;
                if (faces[j] > cap)
                {
                    double capped = Math.Max(cap, rawHalf[j]);
                    string inside = cap < rawHalf[j] + raw.MarginM ? " (INSIDE THE BOX'S MARGIN)" : "";
                    capNotes.Add(FormattableString.Invariant(
                        $"{raw.Name.ToUpperInvariant()}: GROWN {capped - rawHalf[j]:F1} m TOWARD THE CATCH, NOT {faces[j] - rawHalf[j]:F1} m: THE GAP FOR THE COM IS {axisOut - capped:F1} m{inside}"));
                    faces[j] = capped;
                }
            }
            notes?.Add(FormattableString.Invariant($"{raw.Name.ToUpperInvariant()}: NOT KEPT OUT AT THE HULL POINTS, {closedBy}: KEPT THE COM-ONLY GROWTH"));
            notes?.AddRange(capNotes);
            boxes[b * perBox] = box;
            for (int p = 1; p < perBox; p++)
                boxes[b * perBox + p] = box.AsRepeat();
        }

        UprightWindow? upLoose = null, upTight = null;
        if (double.IsFinite(uprightDeg) && uprightDeg > 0.0)
        {
            double hu = spec.UprightAboveM > 0.0 ? spec.UprightAboveM
                : boxes.Length > 0 ? boxes.Max(b => b.TopZ - b.AxisOffsetM) - zf
                : DefaultUprightBelowM;
            hu = Math.Max(hu, 0.0);
            double ramp = Math.Max(spec.UprightRampM, 1.0);
            double rhoCraft = Math.Sin(0.5 * Math.Clamp(craftTiltDeg, 0.0, 179.0) * Math.PI / 180.0);
            UprightWindow Window(double deg)
            {
                double rhoC = Math.Sin(0.5 * Math.Max(deg, 0.05) * Math.PI / 180.0);
                return new UprightWindow(rhoC, Math.Max(rhoCraft - rhoC, 0.0) / ramp, hu);
            }
            upLoose = Window(uprightDeg);
            upTight = spec.UprightSoft ? upLoose : Window(uprightDeg - TightenUprightDeg * tighten);
        }

        ApproachEnvelope? envLoose = null, envTight = null;
        if (spec.ApproachDecelMs2 > 0.0)
        {
            double ve = Math.Max(spec.ApproachEndSpeedMs, 0.5);
            envLoose = new ApproachEnvelope(spec.ApproachDecelMs2, ve);
            envTight = new ApproachEnvelope(spec.ApproachDecelMs2 * (1.0 - TightenDecelShare * tighten), ve);
        }

        return new CatchCorridorValues
        {
            Funnel = loose?.Scaled(1.0 - TightenFunnelShare * tighten),
            FunnelLoose = loose,
            EtaOffsetM = etaOffsetM,
            Upright = upTight,
            UprightLoose = upLoose,
            Envelope = envTight,
            EnvelopeLoose = envLoose,
            Boxes = boxes,
            KeepOutDeltaM = TightenKeepOutM * tighten,
            MassFloorKg = Math.Max(massFloorKg, 0.0),
            Tighten = tighten,
            UprightAtIntervalLow = uprightAtIntervalLow,
            UprightSoft = spec.UprightSoft && upLoose != null,
            UprightWeight = upLoose != null ? spec.UprightWeight : double.NaN,
            Band = BandOf(spec),
        };
    }

    /// <summary>How much faster than the craft's least braking the envelope must allow, at its tightened rate.</summary>
    public const double EnvelopeBrakingShare = 1.25;

    /// <summary>
    /// The envelope for a craft that cannot brake as gently as it asks: a craft whose engines at their floor decelerate it, at its lightest, by more than the
    /// envelope's rate stops above the catch and cannot hover, so no plan meets the envelope at all (the 2026-11-28 Starship on its three-engine group: 21 m/s^2 at
    /// the floor against 5; the standby never had a plan to fly and never handed over, --catch-replay). The envelope is then scaled up, both versions together, so
    /// its tightened rate is EnvelopeBrakingShare times the craft's least braking. <paramref name="values"/> itself when it already allows that, or has no envelope.
    /// </summary>
    public static CatchCorridorValues ForBraking(CatchCorridorValues values, double floorThrustN, double lightestMassKg, double gravityMs2)
    {
        if (values.Envelope is not { } tight || values.EnvelopeLoose is not { } loose || !(floorThrustN > 0.0) || !(lightestMassKg > 0.0) || !(tight.DecelMs2 > 0.0))
            return values;
        double least = floorThrustN / lightestMassKg - gravityMs2;
        double need = EnvelopeBrakingShare * least;
        if (!(need > tight.DecelMs2) || !double.IsFinite(need))
            return values;
        double k = need / tight.DecelMs2;
        return new CatchCorridorValues
        {
            Funnel = values.Funnel,
            FunnelLoose = values.FunnelLoose,
            EtaOffsetM = values.EtaOffsetM,
            Upright = values.Upright,
            UprightLoose = values.UprightLoose,
            Envelope = new ApproachEnvelope(tight.DecelMs2 * k, tight.EndSpeedMs),
            EnvelopeLoose = new ApproachEnvelope(loose.DecelMs2 * k, loose.EndSpeedMs),
            Boxes = values.Boxes,
            KeepOutDeltaM = values.KeepOutDeltaM,
            MassFloorKg = values.MassFloorKg,
            Tighten = values.Tighten,
            UprightAtIntervalLow = values.UprightAtIntervalLow,
            UprightSoft = values.UprightSoft,
            UprightWeight = values.UprightWeight,
            Band = values.Band,
        };
    }

    /// <summary>The first box whose inflated volume holds the plan's end (the CoM on the catch's vertical at <paramref name="zf"/>), or null: a catch point too low for the craft over that structure.</summary>
    public static KeepOutBox? EndInside(CatchCorridorValues values, double zf)
    {
        foreach (KeepOutBox b in values.Boxes)
            if (b.Clearance(0.0, 0.0, zf) < 0.0)
                return b;
        return null;
    }
}

/// <summary>How much of the standby's corridor margin a plan uses, worst node first, each family normalised by what the tightening took there (Scvx6DofSolver.CatchExcessOf). Zeros without a catch.</summary>
public sealed record CatchExcess(double Worst, string Family, int Node, double FunnelM, double KeepOutM, double UprightDeg, double EnvelopeMs, double MassKg)
{
    /// <summary>How deep the hull is inside a keep-out box at its worst node, m (0 when it keeps out): a plan with any is not physical (IgnitionSearch.Judge, the gate).</summary>
    public double KeepOutInsideM { get; init; }
    /// <summary>The box and hull point of <see cref="KeepOutInsideM"/>, and its node; empty and -1 for none.</summary>
    public string KeepOutInsideBox { get; init; } = "";
    public int KeepOutInsideNode { get; init; } = -1;

    public static readonly CatchExcess None = new(0.0, "", -1, 0.0, 0.0, 0.0, 0.0, 0.0);

    /// <summary>
    /// The worst normalised excess of the corridor's geometry alone (funnel, boxes, tilt, speed), the mass floor left out: what the hand-over's margin rule reads
    /// (CatchApproachRules.MarginReading). <see cref="Worst"/> counts a plan that ends under the mass floor as 1 (PROPELLANT), a flag rather than a margin: the
    /// standby's warm plans from 2 km swing their burn while they settle, and two of them in a row under the floor handed 2026-11-29 catches over 23-27 s before
    /// their ignition, where handing over can win nothing back.
    /// </summary>
    public double GeometryWorst { get; init; }

    /// <summary>The family of <see cref="GeometryWorst"/>; empty when the geometry is within its floors.</summary>
    public string GeometryFamily { get; init; } = "";

    /// <summary>The node of <see cref="GeometryWorst"/>, -1 for none: <see cref="Node"/> is the last node's when PROPELLANT is the worst.</summary>
    public int GeometryNode { get; init; } = -1;
}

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

    /// <summary>Whether this layout adds anything to the problem.</summary>
    public bool Any => Funnel || Upright || Envelope || Boxes > 0 || MassFloor;

    /// <summary>The layout of a set of values: what they carry.</summary>
    public static CatchCorridorLayout Of(CatchCorridorValues v)
        => new(v.Funnel != null, v.Upright != null, v.Envelope != null, v.Boxes.Length, v.MassFloorKg > 0.0);

    /// <summary>Whether values fit this layout: the same families and box count. A mismatch writes the rows inactive.</summary>
    public bool Fits(CatchCorridorValues? v)
        => v != null && (v.Funnel != null) == Funnel && (v.Upright != null) == Upright && (v.Envelope != null) == Envelope
           && v.Boxes.Length == Boxes && (v.MassFloorKg > 0.0) == MassFloor;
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

    /// <summary>The wall with every radius scaled by k (the standby's tightening).</summary>
    public FunnelWall Scaled(double k) => new(R0 * k, S0 * k, C * k, NeckM, TopM);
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
/// THE TRIM LEAN: the hull attitude, as a rotation in the model's body axes, at which the engines' trimmed thrust is vertical; default (zero) for none, a balanced
/// cluster's. An engine choice off the axis (Starship's one landing Raptor) holds its own moment with a steady gimbal deflection, the trim (Scvx6DofConfig.GimbalTrimX/Y:
/// tdx/T, tdy/T): the thrust then runs through the centre of mass along (tx, ty, 1), so an UPRIGHT hull pushes sideways at g tan(trim) whatever the plan does
/// with its attitude. A catch's upright window centred on vertical then leaves only window - trim to stand against everything else (the 2026-11-29 flights: a
/// 2.73 deg trim against a 3 deg window left 0.05 m/s^2, under the learnt 0.12-0.16 m/s^2 toward the tower, and the ship drifted into the arms at 1 m/s on plans
/// that made up the difference with phantom velocity). Leaned by the trim, the hull's thrust is vertical, and the window is centred there.
/// <para>
/// A unit quaternion (W, X, Y, 0), W = sqrt(1 - X^2 - Y^2): the rotation by delta = atan|t| about n = (ty, -tx, 0)/|t|, which takes the body's (tx, ty, 1) onto its
/// +z. An attitude q = yaw (x) lean (Hamilton product, scalar first, body to site as Dynamics6Dof) holds the trimmed thrust vertical at any yaw, and
/// q (x) conj(lean) is the attitude's rotation away from that: its x and y components are the half-angle sine of the trimmed thrust's tilt from vertical, linear
/// in q with constant coefficients (<see cref="TiltOf"/>), so the window centred on the lean is the same second-order cone with two more entries a row.
/// </para>
/// </summary>
public readonly record struct CatchLean(double X, double Y)
{
    /// <summary>A trim under this tangent is no lean (a balanced cluster's rounding).</summary>
    public const double MinTrimTan = 1e-4;

    /// <summary>The most the lean may tilt the craft's fitting line (its pins) from the horizontal, deg: the component of the lean about the axis across that line is held to this, the rest of the trim's side force left to the plan. The one catcher so far (KSAStarbase) waves off on a pin-line tilt over 2 deg below 1 m above its rails.</summary>
    public const double LineTiltMaxDeg = 1.0;

    public double W => Math.Sqrt(Math.Max(1.0 - X * X - Y * Y, 0.0));
    public bool IsIdentity => X == 0.0 && Y == 0.0;

    /// <summary>The lean's angle from upright, deg.</summary>
    public double Deg => 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(X * X + Y * Y), 0.0, 1.0)) * 180.0 / Math.PI;

    /// <summary>
    /// The lean for a trim of (<paramref name="trimX"/>, <paramref name="trimY"/>) = (tdx/T, tdy/T) at the centre of the gimbals' cone (Scvx6DofConfig.GimbalTrimX/Y). With the
    /// fitting line (<paramref name="lineX"/>, <paramref name="lineY"/>: the pins' direction in the same body axes) the part of the lean that tilts that line, the
    /// rotation about the horizontal axis across it, is held to <paramref name="lineTiltMaxDeg"/>; the part about the line itself leaves it level. Default for no trim.
    /// </summary>
    public static CatchLean FromTrim(double trimX, double trimY, double lineX = double.NaN, double lineY = double.NaN, double lineTiltMaxDeg = LineTiltMaxDeg)
    {
        double t = Math.Sqrt(trimX * trimX + trimY * trimY);
        if (!double.IsFinite(t) || !(t > MinTrimTan))
            return default;
        double delta = Math.Atan(t);
        // The rotation vector delta n, n = (ty, -tx, 0) / |t|.
        double rx = delta * trimY / t, ry = -delta * trimX / t;
        double line = Math.Sqrt(lineX * lineX + lineY * lineY);
        if (double.IsFinite(line) && line > 0.2)
        {
            double px = lineX / line, py = lineY / line;
            double along = rx * px + ry * py;
            double qx = rx - along * px, qy = ry - along * py;
            double across = Math.Sqrt(qx * qx + qy * qy), cap = Math.Max(lineTiltMaxDeg, 0.0) * Math.PI / 180.0;
            if (across > cap)
            {
                qx *= cap / across;
                qy *= cap / across;
            }
            rx = along * px + qx;
            ry = along * py + qy;
        }
        return FromRotation(rx, ry);
    }

    /// <summary>The lean of the rotation vector (rx, ry, 0), rad.</summary>
    public static CatchLean FromRotation(double rx, double ry)
    {
        double a = Math.Sqrt(rx * rx + ry * ry);
        if (!(a > 0.0) || !double.IsFinite(a))
            return default;
        double s = Math.Sin(0.5 * a) / a;
        return new CatchLean(s * rx, s * ry);
    }

    /// <summary>The same lean about the same axis, by <paramref name="deg"/> instead.</summary>
    public CatchLean WithDeg(double deg)
    {
        double v = Math.Sqrt(X * X + Y * Y);
        if (!(v > 0.0) || !(deg > 0.0))
            return default;
        double s = Math.Sin(0.5 * deg * Math.PI / 180.0) / v;
        return new CatchLean(X * s, Y * s);
    }

    /// <summary>The x and y components of q (x) conj(lean): the half-angle sine of the attitude's turn from the lean, as the upright window's rows read it. The lean's own (W, X, Y, 0) gives (0, 0); no lean, (qx, qy).</summary>
    public (double X, double Y) TiltOf(double qw, double qx, double qy, double qz)
    {
        if (IsIdentity)
            return (qx, qy);
        double w = W;
        return (w * qx - X * qw + Y * qz, w * qy - Y * qw - X * qz);
    }

    /// <summary>||TiltOf||: sqrt(qx^2 + qy^2), as it always was, without a lean.</summary>
    public double TiltNorm(double qw, double qx, double qy, double qz)
    {
        if (IsIdentity)
            return Math.Sqrt(qx * qx + qy * qy);
        (double a, double b) = TiltOf(qw, qx, qy, qz);
        return Math.Sqrt(a * a + b * b);
    }

    /// <summary>The attitude yaw (x) lean for the yaw (<paramref name="cw"/>, 0, 0, <paramref name="cz"/>): the catch's end attitude at its heading, the trimmed thrust vertical.</summary>
    public (double W, double X, double Y, double Z) After(double cw, double cz)
    {
        double w = W;
        return (cw * w, cw * X - cz * Y, cw * Y + cz * X, cz * w);
    }

    /// <summary>The body +z (the hull's axis) in the site frame at attitude q.</summary>
    public static (double X, double Y, double Z) Axis(double qw, double qx, double qy, double qz)
        => (2.0 * (qx * qz + qw * qy), 2.0 * (qy * qz - qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy));

    /// <summary>A body vector in the site frame at attitude q (Dynamics6Dof's R(q)).</summary>
    public static (double X, double Y, double Z) Rotate(double qw, double qx, double qy, double qz, double bx, double by, double bz)
        => ((1.0 - 2.0 * (qy * qy + qz * qz)) * bx + 2.0 * (qx * qy - qw * qz) * by + 2.0 * (qx * qz + qw * qy) * bz,
            2.0 * (qx * qy + qw * qz) * bx + (1.0 - 2.0 * (qx * qx + qz * qz)) * by + 2.0 * (qy * qz - qw * qx) * bz,
            2.0 * (qx * qz - qw * qy) * bx + 2.0 * (qy * qz + qw * qx) * by + (1.0 - 2.0 * (qx * qx + qy * qy)) * bz);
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

    /// <summary>The largest signed face distance: positive outside the box, negative by the depth inside it.</summary>
    public double Clearance(double x, double y, double z)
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
    /// The engines' trim lean the upright window is centred on (CatchLean; CatchCorridorBuilder.LeanWithin): the window holds the trimmed thrust's tilt from vertical,
    /// ||(q (x) conj(lean))_xy||, rather than the hull's, and the last seconds' tilt price is centred on the plan's end attitude (which the guidance leans by it,
    /// GuidanceWindow.TerminalAttitude). Default, no lean: the window on vertical, exactly as before. Read only where the config has a trim (Scvx6DofSolver.SetCatchValues
    /// drops it otherwise), so the subproblem's pattern stays fixed for the solver's life.
    /// </summary>
    public CatchLean Lean { get; init; }

    /// <summary>These values with another lean, every other number the same.</summary>
    public CatchCorridorValues WithLean(CatchLean lean) => new()
    {
        Funnel = Funnel, FunnelLoose = FunnelLoose, EtaOffsetM = EtaOffsetM, Upright = Upright, UprightLoose = UprightLoose,
        Envelope = Envelope, EnvelopeLoose = EnvelopeLoose, Boxes = Boxes, KeepOutDeltaM = KeepOutDeltaM, MassFloorKg = MassFloorKg,
        Tighten = Tighten, UprightAtIntervalLow = UprightAtIntervalLow, Lean = lean,
    };

    /// <summary>Every number finite, so nothing poisons the native solver.</summary>
    public bool IsUsable
    {
        get
        {
            static bool Finite(params double[] v) => v.All(double.IsFinite);
            if (Funnel is { } f && !Finite(f.R0, f.S0, f.C, f.NeckM, f.TopM)) return false;
            if (Upright is { } u && !Finite(u.RhoC, u.SigmaR, u.HuM)) return false;
            if (Envelope is { } e && !Finite(e.DecelMs2, e.EndSpeedMs)) return false;
            foreach (KeepOutBox b in Boxes)
                if (!Finite(b.Center) || !Finite(b.Along) || !Finite(b.Across) || !Finite(b.Up) || !Finite(b.FaceHalf)) return false;
            return Finite(EtaOffsetM, KeepOutDeltaM, MassFloorKg, Tighten, Lean.X, Lean.Y);
        }
    }
}

/// <summary>A keep-out box as the catcher declares it, raw, in the site frame relative to the catch point: centre, unit along and up axes (across = up x along), half sizes and margin.</summary>
public sealed record CatchSiteBox(string Name, double[] Center, double[] Along, double[] Up, double HalfAlong, double HalfAcross, double HalfUp, double MarginM)
{
    public double[] Across => CatchCorridorBuilder.Cross(Up, Along);
}

/// <summary>The catcher's corridor numbers in the site frame: what the catch point file declares, placed where the catch stands now. NaN or 0 leaves a family out.</summary>
public sealed record CatchCorridorSpec
{
    public double FunnelR0 { get; init; } = double.NaN;
    public double FunnelS0 { get; init; } = double.NaN;
    public double FunnelNeckM { get; init; }
    public double FunnelTopM { get; init; } = double.NaN;
    public double FunnelRTopM { get; init; } = double.NaN;
    /// <summary>The catcher's tolerance on the catch point's place along the open side and across it while the hull is in the band above the catch point (NaN: none).</summary>
    public double CaptureAlongM { get; init; } = double.NaN;
    public double CaptureAcrossM { get; init; } = double.NaN;
    public double CaptureBandBottomM { get; init; } = double.NaN;
    public double CaptureBandTopM { get; init; } = double.NaN;
    public double UprightTiltDeg { get; init; } = double.NaN;
    /// <summary>The most the hull's axis may lean from vertical where the upright window holds, deg, when the window is centred on a trim lean (CatchCorridorBuilder.LeanWithin); NaN for CatchCorridorBuilder.DefaultUprightMaxTiltDeg.</summary>
    public double UprightMaxTiltDeg { get; init; } = double.NaN;
    /// <summary>
    /// Where a plan leaned by its trim ends with the hull's axis on the catch's vertical, m below the fitting (0: at the fitting, the pins on it). The one catcher so far
    /// (KSAStarbase) measures the axis where it meets its datum, 3 m and more under the pins, so a fitting on the vertical reads (3 + dz) tan(lean) toward the side the
    /// tail leans to.
    /// </summary>
    public double AxisAimBelowFittingM { get; init; }
    public double UprightAboveM { get; init; }
    public double UprightRampM { get; init; } = 30.0;
    public double ApproachDecelMs2 { get; init; }
    public double ApproachEndSpeedMs { get; init; } = 1.0;
    public CatchSiteBox[] Boxes { get; init; } = [];

    public bool HasFunnel => double.IsFinite(FunnelR0) && double.IsFinite(FunnelS0) && double.IsFinite(FunnelTopM) && double.IsFinite(FunnelRTopM);
    public bool HasCapture => double.IsFinite(CaptureAlongM) && double.IsFinite(CaptureAcrossM) && double.IsFinite(CaptureBandBottomM) && double.IsFinite(CaptureBandTopM);
}

/// <summary>The craft's hull for the corridor: a cylinder of RadiusM about the thrust axis from LDownM under the CoM to LUpM over it, and its fitting's height above the CoM, m.</summary>
public readonly record struct CatchHull(double LDownM, double LUpM, double RadiusM, double FittingAboveComM);

/// <summary>Builds the corridor's values from the catcher's spec, the craft's hull and the plan's end, and says what it had to change.</summary>
public static class CatchCorridorBuilder
{
    /// <summary>What the standby's tightening takes: of the funnel's radius, of the envelope's deceleration, off the upright tilt (deg), and the clearance it adds to every box (m).</summary>
    public const double TightenFunnelShare = 0.2, TightenDecelShare = 0.15, TightenUprightDeg = 0.5, TightenKeepOutM = 1.0;

    /// <summary>A lateral face is one whose normal is within this of horizontal, deg.</summary>
    public const double LateralFaceDeg = 10.0;

    /// <summary>A capped face stays this far outside the funnel, m.</summary>
    public const double CapClearanceM = 0.25;

    /// <summary>The pins' allowance beyond the funnel and their tilt offset inside the capture box, m.</summary>
    public const double CaptureAllowanceM = 0.75;

    /// <summary>The height below which the upright window holds when no box says, m above the plan's end.</summary>
    public const double DefaultUprightBelowM = 40.0;

    /// <summary>The most the hull's axis leans from vertical in a window centred on a trim lean, when the catch does not say (CatchCorridorSpec.UprightMaxTiltDeg), deg: under the one catcher so far's (KSAStarbase's) 5 deg axis-tilt wave-off.</summary>
    public const double DefaultUprightMaxTiltDeg = 4.5;

    /// <summary>The least radius a window centred on a trim lean keeps about it, deg: a lean that would leave less under the hull's limit is cut to leave this.</summary>
    public const double MinLeanWindowDeg = 1.0;

    /// <summary>
    /// THE TRIM LEAN WITHIN THE CATCH'S TILT (CatchLean): the lean the plan's end and its upright window are centred on, and the window's radius about it, deg. The window's
    /// radius is the catch's upright tilt, cut so the lean plus it stays within the hull's limit (<see cref="CatchCorridorSpec.UprightMaxTiltDeg"/>, else
    /// <see cref="DefaultUprightMaxTiltDeg"/>); a lean that would leave under <see cref="MinLeanWindowDeg"/> is cut to leave that, and the rest of its trim is the plan's to
    /// hold. A catch with no window (no uprightTiltDeg) still holds the lean itself within the hull's limit; one whose window is 0 deg keeps no radius about it.
    /// Idempotent, so the guidance's end attitude (GuidanceWindow.CatchLeanFor, LeanCatchEnd) and the corridor (Build) read the same lean and the same radius. No lean:
    /// the catch's own tilt, held within an uprightMaxTiltDeg the catch states (never the default, so a balanced craft's window is what it always was).
    /// </summary>
    public static CatchLean LeanWithin(CatchCorridorSpec spec, CatchLean lean, out double radiusDeg, List<string>? notes = null)
        => LeanWithin(spec.UprightTiltDeg, spec.UprightMaxTiltDeg, lean, out radiusDeg, notes);

    public static CatchLean LeanWithin(double uprightTiltDeg, double uprightMaxTiltDeg, CatchLean lean, out double radiusDeg, List<string>? notes = null)
    {
        bool window = double.IsFinite(uprightTiltDeg) && uprightTiltDeg >= 0.0;
        bool stated = double.IsFinite(uprightMaxTiltDeg) && uprightMaxTiltDeg > 0.0;
        double maxDeg = stated ? uprightMaxTiltDeg : DefaultUprightMaxTiltDeg;
        if (lean.IsIdentity)
        {
            // WHY the stated limit here too (2026-11-29 review): a lean cut to nothing by a limit under MinLeanWindowDeg came back on the next call as no lean at the
            // catch's full tilt, past the limit the first call had held it to.
            radiusDeg = window && stated ? Math.Min(uprightTiltDeg, maxDeg) : uprightTiltDeg;
            return lean;
        }
        // The window's least radius about the lean, and the lean at most the limit less it.
        double keepDeg = window ? Math.Min(uprightTiltDeg, MinLeanWindowDeg) : 0.0;
        double leanDeg = lean.Deg, asked = leanDeg;
        if (leanDeg > maxDeg - keepDeg + 1e-9)
        {
            leanDeg = Math.Max(maxDeg - keepDeg, 0.0);
            lean = lean.WithDeg(leanDeg);
            leanDeg = lean.Deg;
        }
        string cut = leanDeg < asked - 1e-6 ? FormattableString.Invariant($" (NOT {asked:F1}: THE HULL'S LIMIT IS {maxDeg:F1} deg)") : "";
        if (!window)
        {
            // WHY (2026-11-29 review): a catch with no window returned the lean as given, so a 5 deg trim ended the hull past the catcher's 5 deg axis-tilt wave-off.
            radiusDeg = uprightTiltDeg;
            notes?.Add(FormattableString.Invariant($"THE PLAN ENDS ON THE ENGINES' TRIM: THE HULL LEANS {leanDeg:F1} deg{cut}"));
            return lean;
        }
        radiusDeg = Math.Min(uprightTiltDeg, Math.Max(maxDeg - leanDeg, 0.0));
        notes?.Add(FormattableString.Invariant(
            $"UPRIGHT WINDOW ON THE ENGINES' TRIM: THE HULL LEANS {leanDeg:F1} deg{cut}, {radiusDeg:F1} deg ABOUT IT, AT MOST {leanDeg + radiusDeg:F1} deg FROM VERTICAL"));
        return lean;
    }

    /// <summary>The yaw error the capture check allows a leaned craft, deg: the heading swings the leaned axis, and the pins with it by |fitting above CoM| sin(lean) sin(this). The one catcher so far waves off on a roll over 8 deg below 3 m.</summary>
    public const double CaptureYawAllowanceDeg = 10.0;

    /// <summary>
    /// How far a plan leaned by <paramref name="lean"/> ends its CoM off the catch's vertical, m (GuidanceWindow.LeanCatchEnd): the hull's axis meets the vertical
    /// <see cref="CatchCorridorSpec.AxisAimBelowFittingM"/> under the fitting, so the CoM is |fitting above CoM - that| sin(lean) off it. 0 without a lean.
    /// </summary>
    public static double LeanEndOffsetM(CatchCorridorSpec spec, CatchHull hull, CatchLean lean)
        => lean.IsIdentity ? 0.0 : Math.Abs(hull.FittingAboveComM - AimBelow(spec)) * Math.Sin(lean.Deg * Math.PI / 180.0);

    /// <summary>How far the leaned plan's fitting (the pins) ends off the catch's vertical, plus their swing with a heading error (CaptureYawAllowanceDeg), m. 0 without a lean.</summary>
    public static double LeanPinsOffsetM(CatchCorridorSpec spec, CatchHull hull, CatchLean lean)
    {
        if (lean.IsIdentity)
            return 0.0;
        double s = Math.Sin(lean.Deg * Math.PI / 180.0);
        return Math.Abs(AimBelow(spec)) * s + Math.Abs(hull.FittingAboveComM) * s * Math.Sin(CaptureYawAllowanceDeg * Math.PI / 180.0);
    }

    private static double AimBelow(CatchCorridorSpec spec) => double.IsFinite(spec.AxisAimBelowFittingM) ? spec.AxisAimBelowFittingM : 0.0;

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
    /// </summary>
    /// <param name="tiltDeg">The tilt the pins swing through about the plan's end attitude, deg: the upright window's radius about the trim lean (LeanWithin); NaN for the spec's own.</param>
    /// <param name="pinsOffsetM">How far the plan's end puts the pins off the catch's vertical, m, and their swing with a heading error: LeanPinsOffsetM for a leaned plan, 0 otherwise.</param>
    public static FunnelWall? CaptureChecked(CatchCorridorSpec spec, CatchHull hull, out double scale, out double etaBand, double tiltDeg = double.NaN, double pinsOffsetM = 0.0)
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
        double tilt = double.IsFinite(tiltDeg) ? tiltDeg : double.IsFinite(spec.UprightTiltDeg) ? spec.UprightTiltDeg : 0.0;
        double limit = Math.Min(spec.CaptureAlongM, spec.CaptureAcrossM) - Math.Abs(hull.FittingAboveComM) * Math.Sin(tilt * Math.PI / 180.0) - CaptureAllowanceM
                       - Math.Max(pinsOffsetM, 0.0);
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
    /// node's least mass (0 for none). <paramref name="notes"/> gets what was changed: a narrowed funnel, a capped box.
    /// </summary>
    /// <param name="uprightAtIntervalLow">CatchCorridorValues.UprightAtIntervalLow: touchdown guidance's corridor, not the standby's.</param>
    public static CatchCorridorValues Build(CatchCorridorSpec spec, CatchHull hull, double zf, double craftTiltDeg, double tighten, double massFloorKg,
                                            List<string>? notes = null, double etaOffsetM = 0.3, bool uprightAtIntervalLow = false, CatchLean lean = default)
    {
        tighten = Math.Clamp(tighten, 0.0, 1.0);
        // The window about the trim lean (LeanWithin): its radius about the lean for the window and the pins' swing, the lean plus it for the hull's reach into the boxes.
        lean = LeanWithin(spec, lean, out double uprightDeg, notes);
        double reachDeg = !lean.IsIdentity && double.IsFinite(uprightDeg) ? lean.Deg + uprightDeg : uprightDeg;
        // A leaned plan's CoM ends off the catch's vertical (LeanEndOffsetM), and the funnel with it: its wall reaches that much further toward a box. Its pins end off it too (LeanPinsOffsetM).
        double endOffM = LeanEndOffsetM(spec, hull, lean);
        FunnelWall? loose = CaptureChecked(spec, hull, out double scale, out double etaBand, uprightDeg, LeanPinsOffsetM(spec, hull, lean));
        if (loose != null && scale < 1.0)
            notes?.Add(FormattableString.Invariant($"FUNNEL NARROWED TO {loose.F(etaBand):F1} m AT THE ARMS ({scale:P0} of the declared radius, at {etaBand:F0} m above the catch point)"));

        // The boxes, grown and capped: an inflated lateral face that faces the catch's vertical stays outside the funnel (or the CapClearanceM without one) up to the box's inflated top.
        var boxes = new KeepOutBox[spec.Boxes.Length];
        for (int b = 0; b < spec.Boxes.Length; b++)
        {
            CatchSiteBox raw = spec.Boxes[b];
            double[] across = raw.Across;
            double[] faces = InflatedFaces(raw, hull, reachDeg, craftTiltDeg);
            var box = new KeepOutBox(raw.Name, raw.Center, raw.Along, across, raw.Up, faces, raw.HalfAlong, raw.HalfAcross, raw.HalfUp, raw.MarginM);
            double etaTop = box.TopZ - zf + etaOffsetM;
            // WHY endOffM (2026-11-29 review): the funnel is centred on the plan's end, 0.6 m off the vertical toward the tower for the Starship's trim, and a cap from the vertical left its wall 0.45 m inside the grown box.
            double keep = (loose?.F(Math.Max(etaTop, 0.0)) ?? 0.0) + CapClearanceM + endOffM;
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
                    notes?.Add(FormattableString.Invariant(
                        $"{raw.Name.ToUpperInvariant()}: GROWN {capped - rawHalf[j]:F1} m TOWARD THE CATCH, NOT {faces[j] - rawHalf[j]:F1} m: THE GAP FOR THE COM IS {axisOut - capped - endOffM:F1} m{inside}"));
                    faces[j] = capped;
                }
            }
            boxes[b] = box;
        }

        UprightWindow? upLoose = null, upTight = null;
        if (double.IsFinite(uprightDeg) && uprightDeg > 0.0)
        {
            double hu = spec.UprightAboveM > 0.0 ? spec.UprightAboveM
                : boxes.Length > 0 ? boxes.Max(b => b.TopZ) - zf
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
            upTight = Window(uprightDeg - TightenUprightDeg * tighten);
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
            Lean = lean,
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
            Lean = values.Lean,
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
    public static readonly CatchExcess None = new(0.0, "", -1, 0.0, 0.0, 0.0, 0.0, 0.0);
}

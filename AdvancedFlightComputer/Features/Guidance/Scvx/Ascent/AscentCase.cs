namespace AdvancedFlightComputer.Guidance.Scvx.Ascent;

/// <summary>
/// One ascent problem turned into what the solver works with: canonical units, the per-stage node mesh, and every constant the subproblem, the merit and the seed share. Built once per solve and read-only afterwards.
///
/// THE MESH IS THE SCRIPT'S. Each stage gets its own block of nodes evenly spaced in its own tau in [0, 1], stretched by that stage's free burn time sigma_i. The last node of one stage and the first of the next are the same instant, joined by the separation jump rather than by an integrated interval.
/// One exception: a first stage pinned straight up through a pad clearance has its first nodes packed into the climb to it and the rest spread evenly over what is left (<see cref="PadClearanceNodes"/>), so the last pinned node is at the clearance and not up to a whole interval past it.
/// </summary>
internal sealed class AscentCase
{
    public const int NX = AscentDynamics.NX;
    public const int NU = AscentDynamics.NU;

    public readonly AscentProblem Problem;
    public readonly AscentSettings Settings;
    public readonly AscentDynamics Dyn;

    // Mesh.
    public readonly int S, N;
    public readonly bool[] IsCoast;
    public readonly int[] NodeStage, Starts, Ends;
    public readonly double[] Dtau;       // per interval; zero across a staging link
    /// <summary>Each node's place in its own stage, tau in [0, 1]: j / (cnt - 1) on the even mesh, and <see cref="Dtau"/> its differences within a stage.</summary>
    public readonly double[] NodeTau;
    public readonly int[] Coll;          // collocation intervals, in order
    public readonly int[] CollRow;       // interval -> virtual-control row, -1 for a staging link

    // Canonical constants.
    public readonly double[] X0 = new double[NX];
    public readonly double[] LiftoffDir = new double[3];
    public readonly double[][] VerticalDirections;
    public readonly double PadVerticalTime;
    /// <summary>The time to climb the problem's pad clearance straight up, s (AscentProblem.PadClearanceM, <see cref="PadClearanceNodes"/>); NaN when there is none, or it is never climbed.</summary>
    public readonly double PadClearanceSeconds = double.NaN;
    public readonly bool PadRollFits = true;
    public readonly double PadTurnStep;
    /// <summary>The target plane's normal at <see cref="PlaneTurn0"/>, the turn the solve starts from: what the seed flies into and kicks along.</summary>
    public readonly double[] Nhat = new double[3];
    /// <summary>The problem's own plane normal, unturned. <see cref="PlaneNormal"/> turns it.</summary>
    public readonly double[] N0 = new double[3];
    /// <summary>The plane turn the solve starts from: none, or the nearest the bounds allow. See AscentProblem.PlaneTurnMin.</summary>
    public readonly double PlaneTurn0, PlaneTurnMin, PlaneTurnMax;
    public readonly double[] E2 = new double[3];     // in-plane downrange at lift-off
    public readonly double RTarget, VTarget, RvTarget;
    public readonly double RFloor, MFloor;
    public readonly double[] PropC, DryC;
    public readonly double[] SigMin, SigMax;
    /// <summary>Canonical burn time of a stage whose duration is pinned, NaN where it is free.</summary>
    public readonly double[] SigFixed;
    public readonly double[] ThrottleMin;
    public readonly double[] PhysicalThrottleMin;
    /// <summary>Each stage's thrust acceleration limit, canonical, positive infinity where it has none or where its full thrust cannot reach it.</summary>
    public readonly double[] AccC;
    /// <summary>The nodes of the stages with a finite <see cref="AccC"/>, in order.</summary>
    public readonly int[] LimitedNodes;
    /// <summary>The liquid throttle the seed flies each stage at.</summary>
    public readonly double[] SeedThrottle;
    /// <summary>
    /// The propellant constraints, one per run of stages that share a liquid load: the first and last stage of the run, the canonical propellant the run burns, and whether that is exact or a ceiling. A run is exact when a free burn time ends it - its liquid load runs dry - and it is not the last; a ceiling when it is the last, or when a pinned burn ends it and its liquid can come in under the load. A run with no liquid at all needs no row: its solids' drop is fixed by the dynamics.
    /// </summary>
    public readonly (int First, int Last, double PropC, bool Exact)[] Loads;

    /// <summary>
    /// One booster reserve the solve chooses: the boosters leaving at the end of <see cref="Stage"/> keep it (AscentProblem.Recoveries).
    /// R0C is the reserve the stage list already holds back, canonical; the solve's variable is the change from it, between RMinC and RMaxC: none at all, to the same 98 % of the boosters' liquid load UPFG's reserve stops at. Share is the boosters' share of the stage's propellant flow (AscentRecovery.FlowShare): one, or below one for side boosters beside a core that burns on.
    /// </summary>
    public readonly record struct Reserve(int Stage, double R0C, double RMinC, double RMaxC, double Share);

    /// <summary>One booster brought home: the reserve it keeps (an index into <see cref="Reserves"/>), and its need from where that reserve's stage ends, as the oracle prices it for its own site.</summary>
    public readonly record struct Need(int Reserve, BoostbackOracle Oracle);

    /// <summary>The reserves, one per stage that boosters leave from, in stage order; empty when no booster is brought home.</summary>
    public readonly Reserve[] Reserves = [];
    /// <summary>The boosters brought home, one per entry of AscentProblem.Recoveries and in its order.</summary>
    public readonly Need[] Needs = [];

    /// <summary>The first reserve's stage, -1 for none: the single-booster view the warm start uses.</summary>
    public int RecStage => Reserves.Length > 0 ? Reserves[0].Stage : -1;
    /// <summary>Each node's solids, at its fixed second of its stage.</summary>
    public readonly SolidPoint[] NodeSolid;
    public readonly double SigScale;
    public readonly double[] XScale = new double[NX];
    public readonly double[] DScale = new double[NX];
    public readonly double QMax, QAlphaMax;

    /// <summary>The problem made ready to solve. <paramref name="padClearanceBurnS"/>, s, lays a pad clearance's pinned climb at that first-stage burn time instead of the shortest the stage could burn (<see cref="PadClearanceNodes"/>): AscentScvx.Solve's second pass, at the burn its first plan chose. NaN for the first pass.</summary>
    public AscentCase(AscentProblem p, double padClearanceBurnS = double.NaN)
    {
        Problem = p;
        Settings = p.Settings;
        Dyn = new AscentDynamics(p);
        AscentSettings st = Settings;

        S = p.Stages.Length;
        IsCoast = new bool[S];
        int perBurn = Math.Max(3, st.NodesPerStage);
        int perCoast = Math.Max(5, st.CoastNodes);
        Starts = new int[S];
        Ends = new int[S];
        int totalNodes = 0;
        for (int i = 0; i < S; i++)
        {
            IsCoast[i] = p.Stages[i].IsCoast;
            int cnt = IsCoast[i] ? perCoast : perBurn;
            Starts[i] = totalNodes;
            Ends[i] = totalNodes + cnt - 1;
            totalNodes += cnt;
        }
        N = totalNodes;
        NodeStage = new int[N];
        for (int i = 0; i < S; i++)
            for (int k = Starts[i]; k <= Ends[i]; k++) NodeStage[k] = i;

        NodeTau = new double[N];
        for (int i = 0; i < S; i++)
        {
            int cnt = Ends[i] - Starts[i] + 1;
            for (int j = 0; j < cnt; j++)
                NodeTau[Starts[i] + j] = (double)j / (cnt - 1);
        }
        Dtau = new double[N - 1];
        CollRow = new int[N - 1];
        var coll = new List<int>();
        for (int k = 0; k < N - 1; k++)
        {
            if (NodeStage[k] == NodeStage[k + 1])
            {
                // linspace(0, 1, cnt) differenced, matching the uniform per-stage mesh (a pad clearance re-spaces the first stage's later: PadClearanceNodes).
                Dtau[k] = NodeTau[k + 1] - NodeTau[k];
                CollRow[k] = coll.Count;
                coll.Add(k);
            }
            else
            {
                Dtau[k] = 0.0;
                CollRow[k] = -1;
            }
        }
        Coll = coll.ToArray();

        double lu = Dyn.LU, vu = Dyn.VU, tu = Dyn.TU, mu = Dyn.MU;
        for (int i = 0; i < 3; i++)
        {
            X0[i] = p.R0[i] / lu;
            X0[3 + i] = p.V0[i] / vu;
        }
        X0[6] = 1.0;

        double nn = Norm3(p.PlaneNormal);
        for (int i = 0; i < 3; i++) N0[i] = p.PlaneNormal[i] / nn;
        PlaneTurnMin = p.PlaneTurnMin;
        PlaneTurnMax = p.PlaneTurnMax;
        PlaneTurn0 = Math.Clamp(0.0, PlaneTurnMin, PlaneTurnMax);
        PlaneNormal(PlaneTurn0).CopyTo(Nhat, 0);

        // The pad roll follows the local vertical, which is also the usual direction of air-relative lift-off velocity; so does a pad clearance given no lift-off direction of its own.
        double[] up = p.PadRoll != null ? X0[..3] : p.LiftoffDirection ?? (double.IsFinite(p.PadClearanceM) ? X0[..3] : AirVelocity(X0));
        double un = Norm3(up);
        for (int i = 0; i < 3; i++) LiftoffDir[i] = up[i] / un;

        // e2 = normalise(n x e1), e1 the lift-off radial: the in-plane prograde direction the seed kicks toward.
        double r0n = Norm3(X0);
        double e1x = X0[0] / r0n, e1y = X0[1] / r0n, e1z = X0[2] / r0n;
        double cx = Nhat[1] * e1z - Nhat[2] * e1y;
        double cy = Nhat[2] * e1x - Nhat[0] * e1z;
        double cz = Nhat[0] * e1y - Nhat[1] * e1x;
        double cn = Math.Sqrt(cx * cx + cy * cy + cz * cz);
        E2[0] = cx / cn; E2[1] = cy / cn; E2[2] = cz / cn;

        RTarget = p.TargetRadius / lu;
        VTarget = p.TargetSpeed / vu;
        RvTarget = p.TargetRadialRate / (lu * vu);

        RFloor = p.GroundRadius / lu;
        MFloor = p.FinalMassFloor / mu;

        PropC = new double[S];
        DryC = new double[S];
        SigMin = new double[S];
        SigMax = new double[S];
        SigFixed = new double[S];
        ThrottleMin = new double[S];
        PhysicalThrottleMin = new double[S];
        SeedThrottle = new double[S];
        AccC = new double[S];
        for (int i = 0; i < S; i++)
        {
            AscentStage stg = p.Stages[i];
            PropC[i] = stg.PropellantMass / mu;
            DryC[i] = i < S - 1 ? stg.JettisonMass / mu : 0.0;
            if (stg.IsCoast)
            {
                ThrottleMin[i] = 0.0;
                PhysicalThrottleMin[i] = 0.0;
                SeedThrottle[i] = 0.0;
                AccC[i] = double.PositiveInfinity;
                SigFixed[i] = double.NaN;
                SigMin[i] = stg.CoastMinSeconds / tu;
                SigMax[i] = stg.CoastMaxSeconds / tu;
                continue;
            }
            double full = stg.FullBurnTime;
            ThrottleMin[i] = double.IsNaN(stg.ThrottleMin) ? st.ThrottleMin : stg.ThrottleMin;
            PhysicalThrottleMin[i] = stg.PhysicalThrottleMin;
            SeedThrottle[i] = Math.Max(stg.SeedThrottle, Math.Max(ThrottleMin[i], PhysicalThrottleMin[i]));
            AccC[i] = stg.AccelerationLimit / Dyn.AU;
            SigFixed[i] = stg.IsPinned ? stg.FixedBurnTime / tu : double.NaN;
            if (stg.IsPinned)
            {
                SigMin[i] = SigMax[i] = SigFixed[i];
            }
            else
            {
                // The script's 20-700 s, widened only for a stage that could not otherwise burn its load: a long upper-stage burn, or one shorter than the floor.
                SigMin[i] = Math.Min(st.SigmaMinSeconds, 0.5 * full) / tu;
                SigMax[i] = Math.Max(st.SigmaMaxSeconds, 1.1 * full / ThrottleMin[i]) / tu;
            }
        }
        // Relax SigMin on burn stages adjacent to a coast so short pre-coast or circularisation burns are not blocked by SigmaMinSeconds.
        for (int i = 0; i < S; i++)
            if (!IsCoast[i] && !p.Stages[i].IsPinned && ((i > 0 && IsCoast[i - 1]) || (i < S - 1 && IsCoast[i + 1])))
                SigMin[i] = Math.Min(SigMin[i], 1.0 / tu);
        SigScale = st.SigmaTrustSeconds / tu;

        var loads = new List<(int, int, double, bool)>();
        var stageRunFirst = new int[S];
        var stageRunProp = new double[S];
        for (int first = 0; first < S;)
        {
            int last = first;
            while (last < S - 1 && p.Stages[last].LiquidCarriesOver) last++;
            double prop = 0.0;
            bool liquid = false;
            for (int i = first; i <= last; i++)
            {
                prop += PropC[i];
                liquid |= p.Stages[i].HasLiquid;
            }
            for (int i = first; i <= last; i++)
            {
                stageRunFirst[i] = first;
                stageRunProp[i] = prop;
            }
            if (liquid)
                loads.Add((first, last, prop, last < S - 1 && !p.Stages[last].IsPinned));
            first = last + 1;
        }
        Loads = loads.ToArray();

        // A limit binds only on a stage whose highest liquid thrust over its lightest mass passes the backed-off limit, so every other stage drops it and adds nothing to the subproblem.
        // For carry-over runs, accumulate the combined propellant across the chain to widen both minMass and SigMax for every burn half in the run.
        var stageStartMass = new double[S];
        double mStart = X0[AscentDynamics.IM];
        for (int i = 0; i < S; i++)
        {
            stageStartMass[i] = mStart;
            mStart -= PropC[i] + DryC[i];
        }
        for (int i = 0; i < S; i++)
        {
            if (IsCoast[i])
                continue;
            int first = stageRunFirst[i];
            double runProp = stageRunProp[i];
            double dryBefore = 0.0;
            for (int j = first; j < i; j++) dryBefore += DryC[j];
            double mHigh = Math.Max(stageStartMass[first] - dryBefore, stageStartMass[i]);
            double minMass = Math.Max(stageStartMass[first] - runProp - dryBefore, MFloor);
            if (!p.Stages[i].IsPinned && runProp > PropC[i] && p.Stages[i].HasLiquid)
            {
                double fullCombined = runProp / Dyn.MassFlowC(i);
                SigMax[i] = Math.Max(SigMax[i], 1.1 * fullCombined / ThrottleMin[i]);
            }
            if (double.IsFinite(AccC[i]))
            {
                double peak = PeakLiquidThrustC(p.Stages[i]);
                if (peak <= AccC[i] * st.PathBackoff * minMass)
                    AccC[i] = double.PositiveInfinity;
                else if (!p.Stages[i].IsPinned)
                    SigMax[i] = Math.Max(SigMax[i], 1.1 * LimitedBurnTime(i, mHigh, runProp, 1.0, peak) / ThrottleMin[i]);
            }
        }

        var limited = new List<int>();
        for (int k = 0; k < N; k++)
            if (double.IsFinite(AccC[NodeStage[k]]))
                limited.Add(k);
        LimitedNodes = limited.ToArray();

        if (p.Recoveries.Count > 0)
        {
            // One reserve per stage the boosters leave from, in stage order; the problem has checked that boosters sharing a stage agree on it.
            var reserves = new List<Reserve>();
            foreach (AscentRecovery rec in p.Recoveries.OrderBy(r => r.Stage))
            {
                if (reserves.Count > 0 && reserves[^1].Stage == rec.Stage)
                    continue;
                int s = rec.Stage;
                double r0 = rec.InitialReserveKg / mu;
                // The boosters' own load is their share of the stage's, with what they already keep added back.
                double rMax = Math.Max(0.0, 0.98 * (rec.FlowShare * PropC[s] + r0) - r0);
                reserves.Add(new Reserve(s, r0, -r0, rMax, rec.FlowShare));
                // A side booster's core burns its share of the reserve in the next stage, so that stage may run longer than its load as built.
                if (rec.FlowShare < 1.0 && !p.Stages[s + 1].IsPinned && PropC[s + 1] > 0.0)
                {
                    double extra = (rMax + r0) * (1.0 / rec.FlowShare - 1.0);
                    SigMax[s + 1] *= (PropC[s + 1] + extra) / PropC[s + 1];
                }
            }
            Reserves = reserves.ToArray();
            Needs = p.Recoveries.Select(rec => new Need(reserves.FindIndex(r => r.Stage == rec.Stage), new BoostbackOracle(p, rec))).ToArray();
        }

        // The pad clearance before the solids are read off their table: it re-spaces the first stage's nodes, and a solid's node reads its table at its own second.
        int clearanceNodes = 0;
        double clearanceVerticalTime = 0.0, clearanceDirectionTime = double.NaN;
        bool respaced = false;
        if (p.PadRoll == null && double.IsFinite(p.PadClearanceM) && p.PadClearanceM > 0.0 && !IsCoast[0])
        {
            clearanceNodes = PadClearanceNodes(p.PadClearanceM, padClearanceBurnS, out clearanceVerticalTime, out clearanceDirectionTime, out PadClearanceSeconds);
            respaced = clearanceNodes > 0;
        }

        NodeSolid = new SolidPoint[N];
        for (int i = 0; i < S; i++)
        {
            AscentSolidBurn? table = p.Stages[i].Solid;
            if (table == null)
            {
                for (int k = Starts[i]; k <= Ends[i]; k++) NodeSolid[k] = SolidPoint.None;
                continue;
            }
            // Each node at its fixed second of the stage. The collocation integrates the mass flow by trapezoid over the nodes, so it is scaled to make that trapezoid burn exactly the table's grain: otherwise the stage's drop and its propellant disagree by the trapezoid's error, which only the virtual control could absorb.
            double seconds = p.Stages[i].FixedBurnTime;
            int cnt = Ends[i] - Starts[i] + 1;
            int np = table.Pressures;
            var flow = new double[cnt];
            var rows = new double[cnt][];
            double trap = 0.0;
            // The even mesh's seconds as they always were, and a first stage re-spaced for the pad clearance at its own nodes' seconds.
            bool even = !(respaced && i == 0);
            for (int j = 0; j < cnt; j++)
            {
                double t = even ? seconds * j / (cnt - 1) : seconds * NodeTau[Starts[i] + j];
                flow[j] = table.MassFlowAt(t);
                rows[j] = new double[np];
                table.ThrustRow(t, rows[j]);
                if (j > 0) trap += 0.5 * (flow[j - 1] + flow[j]) * (even ? seconds / (cnt - 1) : seconds * Dtau[Starts[i] + j - 1]);
            }
            double burned = table.Propellant(0.0, seconds);
            double scale = trap > 0.0 ? burned / trap : 1.0;
            for (int j = 0; j < cnt; j++)
                NodeSolid[Starts[i] + j] = SolidPoint.AtNode(flow[j] * scale * tu / mu, table.PressureGrid, rows[j]);
        }
        Dyn.BindNodes(NodeStage, NodeSolid);

        for (int i = 0; i < 3; i++)
        {
            XScale[i] = st.PositionTrust;
            XScale[3 + i] = st.VelocityTrust;
            DScale[i] = st.PositionDefectScale;
            DScale[3 + i] = VTarget;
        }
        XScale[6] = 1.0;
        DScale[6] = 1.0;

        QMax = p.QMax;
        QAlphaMax = p.QAlphaMax;

        int lastVertical = 0;
        double directionTime = double.NaN;
        if (p.PadRoll is { } roll)
        {
            double dt = p.Stages[0].FixedBurnTime / (Ends[0] - Starts[0]);
            double clear = AscentSeed.TimeToClearPad(this, roll.ClearanceM, ThrottleMin[0]);
            double deadline = clear + roll.MaxSeconds;
            PadRollFits = deadline <= p.Stages[0].FixedBurnTime;
            if (PadRollFits)
            {
                // Include the first node at or after the deadline so interpolation stays vertical through the roll.
                lastVertical = (int)Math.Min(Ends[0], Math.Ceiling(deadline / dt));
                PadVerticalTime = lastVertical * dt / tu;
                // The squared thrust difference includes four times the product of both throttles times the squared half-angle sine.
                double turn = Math.Min(Math.PI, roll.MaxTurnRateDegS * (Math.PI / 180.0) * dt);
                PadTurnStep = 2.0 * ThrottleMin[0] * Math.Sin(0.5 * turn);
            }
        }
        else if (clearanceNodes > 0)
        {
            lastVertical = clearanceNodes;
            PadVerticalTime = clearanceVerticalTime;
            directionTime = clearanceDirectionTime;
        }
        if (!double.IsFinite(directionTime))
            directionTime = PadVerticalTime;
        VerticalDirections = new double[lastVertical + 1][];
        VerticalDirections[0] = LiftoffDir;
        for (int k = 1; k <= lastVertical; k++)
        {
            VerticalDirections[k] = new double[3];
            PadVertical(k * directionTime / lastVertical, VerticalDirections[k]);
        }
    }

    /// <summary>
    /// THE PAD CLEARANCE PINNED (AscentProblem.PadClearanceM): how many first-stage nodes after node 0 are pinned straight up, so the plan climbs vertically through the clearance; 0 when it cannot be (the stage ends first, or the floor throttle never lifts it). It re-spaces the first stage's nodes so the last of them is at the clearance (<see cref="RespaceFirstStage"/>). <paramref name="verticalTime"/> is the canonical time the seed flies straight up, on the seed's own burn time; <paramref name="directionTime"/> the canonical time the last pinned node's zenith is laid at, the others' in proportion; <paramref name="clearSeconds"/> the time to climb the clearance, s, NaN when it is never climbed.
    ///
    /// THE TIME TO THE CLEARANCE is flown straight up (AscentSeed.TimeToClearPad). A pinned solid burn's: from rest at the floor throttle, as the solid roll program's, since the flight follows that plan by the time since ignition and the craft starts from rest. A liquid one's: at the stage's seed throttle - full thrust, or what holds its acceleration limit, which is what a minimum-propellant plan lifts off at; a liquid floor would often never leave the pad - from the problem's own lift-off velocity (10 m/s up), the plan's own climb. The flight follows a liquid plan by air speed (ConvexAscentProfile.Advance), and the plan, given those 10 m/s, is faster at any height than the craft that started from rest; so the plan's node at the clearance is past the speed the craft has there, and the plan is still straight up where the flight lets its pad hold go. From rest it took a node more on Test Vehicle 1 (pinned to 70 m for a 32 m clearance), which only delayed the plan's own turn.
    ///
    /// THE LAST PINNED NODE IS PUT AT THE CLEARANCE, NOT FOUND PAST IT. On the even mesh the pin had to run to the first node at or after the clearance, and on a coarse first stage that is a whole interval past it: Escaton (TWR 4.6, 1.2 s a node) was held straight up to 105 m for a 40 m clearance, Luna 2's lander (4 s a node) to 120 m for 15 m - in flight the pitch-over then came at the plan's node, at several times the 1.25 vehicle heights the user asked for (review, 2026-12-07). So the first stage's mesh is re-spaced instead: its first nodes share the climb to the clearance, no wider apart than the even mesh's, and the rest spread evenly over the burn after it. The count of nodes, and everything indexed by node, is unchanged; only Dtau and NodeTau move, and everything that integrates or times a node reads those.
    ///
    /// THE NODES STILL MOVE WITH A FREE BURN TIME. A pinned burn's nodes are at fixed seconds, so its last pinned node is at the clearance exactly. A liquid first stage's burn time sigma_0 is the solve's to choose, and its node k is at tau_k sigma_0, so the climb's share of the burn is laid at the shortest the stage could burn - its full load at full thrust, when it must burn it all (an exact load, no booster reserve in it); for a single stage to orbit, what the rocket equation burns for the speed the orbit lacks; half the seed's burn time otherwise, or half its own load's at full thrust if that is shorter (a booster reserve, a carry-over), where the burn is the solve's to cut - and the stage's least burn time (SigMin) is raised to it, which keeps the last pinned node at or past the clearance. Where the shortest is physical that bound can never bind; elsewhere it binds only a burn cut to under half the seed's. The price is that a burn longer than the shortest stays straight up past the clearance by the share it runs over: nothing on a booster that burns its load at full thrust, a few percent of the time on a lander, up to twice the time where the shortest is only half the seed's. So where it ran on more than a little, AscentScvx.Solve lays the climb again at the burn its plan chose (<paramref name="burnS"/>), the least burn time raised only to just under it, and solves once more from that plan.
    ///
    /// THE DIRECTIONS are the pad's zenith at the nodes' times at that least burn time, the last pinned node at the clearance itself: the earliest each can be, and with a physical shortest about where it will be. A burn time that runs longer puts each node later than its zenith by the difference, which the body's spin turns at 7e-5 rad/s: thousandths of a degree over the seconds a pin lasts. Not the seed's burn time: an acceleration-limited seed can burn twenty times longer than the solve does (the interstellar mk1's: its first pinned node laid 39 s of spin, 0.16 deg, off the zenith it reached in 1.4 s).
    /// </summary>
    private int PadClearanceNodes(double clearanceM, double burnS, out double verticalTime, out double directionTime, out double clearSeconds)
    {
        verticalTime = 0.0;
        directionTime = double.NaN;
        int intervals = Ends[0] - Starts[0];
        bool pinned = double.IsFinite(SigFixed[0]);
        double tu = Dyn.TU;
        clearSeconds = AscentSeed.TimeToClearPad(this, clearanceM, pinned ? ThrottleMin[0] : null, fromRest: pinned);
        double clear = clearSeconds / tu;
        if (!double.IsFinite(clear) || intervals < 2)
        {
            clearSeconds = double.NaN;
            return 0;
        }
        double least, seedBurn;
        if (pinned)
        {
            least = seedBurn = SigFixed[0];
        }
        else
        {
            double seed = Math.Clamp(SeedBurnTime(0, X0[AscentDynamics.IM]), SigMin[0], SigMax[0]);
            bool burnsItsLoad = Problem.Stages[0].HasLiquid && Problem.Stages[0].Solid == null
                && Loads.Any(l => l.First == 0 && l.Last == 0 && l.Exact) && !Reserves.Any(r => r.Stage == 0);
            // Half the seed's burn, or of the stage's own load at full thrust where that is shorter: an acceleration-limited seed burns its load at a few percent throttle, twenty times longer than any plan cuts it to.
            double fullLoad = PropC[0] / Dyn.MassFlowC(0);
            double shortest = burnsItsLoad ? fullLoad : PadClearShortShare * Math.Min(seed, fullLoad);
            if (S == 1 && Problem.Stages[0].HasLiquid)
            {
                // A single stage to orbit (a lander's ascent) burns only what the orbit needs, often far under half its load; at the least that is the speed it lacks, at full thrust and its best exhaust velocity - no gravity or drag loss - from the rocket equation.
                double flow = Dyn.MassFlowC(0);
                double ve = PeakLiquidThrustC(Problem.Stages[0]) / flow;
                double lacking = Math.Max(0.0, VTarget - Math.Sqrt(X0[3] * X0[3] + X0[4] * X0[4] + X0[5] * X0[5]));
                double m0 = X0[AscentDynamics.IM];
                shortest = m0 / flow * (1.0 - Math.Exp(-lacking / ve));
            }
            least = Math.Min(shortest, seed);
            // A second pass: the burn the first plan chose, already given just under it (AscentScvx.PadClearanceRelayShare).
            if (double.IsFinite(burnS) && burnS > 0.0)
                least = burnS / tu;
            if (!(least > 0.0) || least > SigMax[0] || !(clear / least < 1.0 - 1.0 / intervals))
                return 0;
            SigMin[0] = Math.Max(SigMin[0], least);
            seedBurn = Math.Max(seed, SigMin[0]);
        }
        // The climb must leave the burn at least one interval after it.
        double share = clear / least;
        if (!(share < 1.0 - 1.0 / intervals))
            return 0;
        int nodes = RespaceFirstStage(share);
        verticalTime = share * seedBurn;
        directionTime = clear;
        return nodes;
    }

    /// <summary>
    /// The first stage's mesh re-spaced for a pad clearance taking <paramref name="share"/> of its burn (<see cref="PadClearanceNodes"/>): as many nodes after node 0 as keep the climb's intervals no wider than the even mesh's, evenly over [0, share], the rest evenly over [share, 1]. Returns the node at the clearance. NodeTau and Dtau are rewritten for the stage; nothing else moves.
    /// </summary>
    private int RespaceFirstStage(double share)
    {
        int intervals = Ends[0] - Starts[0];
        int k = (int)Math.Clamp(Math.Ceiling(share * intervals - 1e-9), 1.0, intervals - 1.0);
        int o = Starts[0];
        for (int j = 0; j <= intervals; j++)
            NodeTau[o + j] = j <= k ? share * j / k : share + (1.0 - share) * (j - k) / (intervals - k);
        NodeTau[o + intervals] = 1.0;
        for (int j = 0; j < intervals; j++)
            Dtau[o + j] = NodeTau[o + j + 1] - NodeTau[o + j];
        return k;
    }

    /// <summary>The share of the seed's burn time a first stage that may cut its burn is assumed to burn at the least, for the pad clearance's node count (<see cref="PadClearanceNodes"/>).</summary>
    private const double PadClearShortShare = 0.5;

    // The pad's zenith rotates in the inertial frame during the hold.
    public void PadVertical(double t, Span<double> direction)
    {
        (double sin, double cos) = Math.SinCos(Dyn.OmegaC * t);
        direction[0] = cos * LiftoffDir[0] - sin * LiftoffDir[1];
        direction[1] = sin * LiftoffDir[0] + cos * LiftoffDir[1];
        direction[2] = LiftoffDir[2];
    }

    /// <summary>Whether the controls hold the pad's pins: straight up at every pinned node (the solid roll program's, or the pad clearance's), and, for the roll program, within its node-to-node turn. True with nothing pinned past node 0.</summary>
    public bool PadRollControlsMet(ReadOnlySpan<double> u)
    {
        if (Problem.PadRoll == null && VerticalDirections.Length <= 1)
            return true;
        if (!PadRollFits || u.Length < N * NU)
            return false;
        const double tolerance = 1e-6;
        for (int k = 0; k < VerticalDirections.Length; k++)
        {
            ReadOnlySpan<double> thrust = u.Slice(k * NU, NU);
            double[] up = VerticalDirections[k];
            double parallel = thrust[0] * up[0] + thrust[1] * up[1] + thrust[2] * up[2];
            if (!(parallel > 0.0))
                return false;
            double x = thrust[0] - parallel * up[0];
            double y = thrust[1] - parallel * up[1];
            double z = thrust[2] - parallel * up[2];
            if (!(x * x + y * y + z * z <= tolerance * tolerance * parallel * parallel))
                return false;
        }
        if (!(PadTurnStep > 0.0))
            return Problem.PadRoll == null;
        double stepLimit = PadTurnStep + tolerance;
        for (int k = 0; k < Ends[0]; k++)
        {
            int j = k * NU;
            double x = u[j + NU] - u[j], y = u[j + NU + 1] - u[j + 1], z = u[j + NU + 2] - u[j + 2];
            if (!(x * x + y * y + z * z <= stepLimit * stepLimit))
                return false;
        }
        return true;
    }

    /// <summary>Per-node control trust-box scale, normalized to the local throttle cap on high-TWR stages.</summary>
    public double ControlTrustScale(int node, ReadOnlySpan<double> x)
    {
        int s = NodeStage[node];
        if (!Settings.ScaleControlTrust || IsCoast[s])
            return 1.0;
        double uCap = LimitedThrottle(s, x);
        if (Problem.Stages[s].HasLiquid)
        {
            double full = Dyn.LiquidThrustC(s, x);
            double m = Math.Max(x[AscentDynamics.IM], 1e-6);
            double aFull = full / m;
            if (aFull > 6.0)
                uCap = Math.Min(uCap, 6.0 / aFull);
        }
        return Math.Clamp(uCap, 0.02, 1.0);
    }

    /// <summary>Per-stage duration trust-box scale, widened on long ballistic coasts.</summary>
    public double StageSigScale(int stage)
        => IsCoast[stage] ? Math.Max(SigScale, 0.5 * (SigMax[stage] - SigMin[stage])) : SigScale;

    /// <summary>Combined canonical propellant in the carry-over chain starting at <paramref name="stage"/>.</summary>
    public double RunPropellantFrom(int stage)
    {
        double prop = PropC[stage];
        int s = stage;
        while (s < S - 1 && Problem.Stages[s].LiquidCarriesOver)
        {
            s++;
            prop += PropC[s];
        }
        return prop;
    }

    /// <summary>The most throttle a stage's acceleration limit leaves it at a state, held at the subproblem's back-off, and 1 for a stage with no limit or no liquid thrust.</summary>
    public double LimitedThrottle(int stage, ReadOnlySpan<double> x)
    {
        if (!double.IsFinite(AccC[stage]))
            return 1.0;
        double full = Dyn.LiquidThrustC(stage, x);
        return full > 0.0 ? Math.Min(1.0, AccC[stage] * Settings.PathBackoff * x[AscentDynamics.IM] / full) : 1.0;
    }

    /// <summary>
    /// The liquid throttle the seed flies a stage at from a state. That is its seed throttle, or less where the seed throttle would push past the stage's acceleration limit, held at the same back-off the subproblem holds the limit to.
    /// </summary>
    public double SeedThrottleAt(int stage, ReadOnlySpan<double> x)
        => IsCoast[stage] ? 0.0 : Math.Max(PhysicalThrottleMin[stage], Math.Min(SeedThrottle[stage], LimitedThrottle(stage, x)));

    /// <summary>
    /// The seed's burn time for a stage's whole load from mass <paramref name="m0"/>, canonical.
    /// It integrates the full-throttle, acceleration-limited and hardware-floor portions using reference thrust.
    /// </summary>
    public double SeedBurnTime(int stage, double m0)
        => IsCoast[stage] ? Problem.Stages[stage].FullBurnTime / Dyn.TU
            : LimitedBurnTime(stage, m0, PropC[stage], SeedThrottle[stage], Dyn.ThrustRefC(stage));

    /// <summary>The seed's burn time for an arbitrary canonical propellant amount <paramref name="propC"/> from mass <paramref name="m0"/>.</summary>
    public double SeedBurnTimeForProp(int stage, double m0, double propC)
        => LimitedBurnTime(stage, m0, propC, SeedThrottle[stage], Dyn.ThrustRefC(stage));

    // The same burn time at throttle theta with the canonical liquid thrust T for canonical propellant propC.
    private double LimitedBurnTime(int stage, double m0, double propC, double theta, double thrust)
    {
        double flow = Dyn.MassFlowC(stage);
        double atFull = propC / (flow * theta);
        if (!double.IsFinite(AccC[stage]))
            return atFull;
        double a = AccC[stage] * Settings.PathBackoff;
        double m1 = m0 - propC;
        double mStar = theta * thrust / a;
        if (!(m1 > 0.0) || mStar <= m1)
            return atFull;
        double physical = PhysicalThrottleMin[stage];
        double mFloorStart = physical * thrust / a;
        if (mFloorStart >= m0)
            return propC / (flow * physical);
        double mLimitedStart = Math.Min(mStar, m0);
        double mLimitedEnd = Math.Max(mFloorStart, m1);
        double tau = thrust / (flow * a);
        double tail = mLimitedEnd > m1 ? (mLimitedEnd - m1) / (flow * physical) : 0.0;
        return (m0 - mLimitedStart) / (flow * theta) + tau * Math.Log(mLimitedStart / mLimitedEnd) + tail;
    }

    // The liquid engines' highest full thrust, canonical: the reference thrust or the most the pressure table gives.
    private double PeakLiquidThrustC(AscentStage stage)
    {
        double peak = stage.Thrust;
        if (stage.ThrustAtPressure != null)
            foreach (double t in stage.ThrustAtPressure)
                peak = Math.Max(peak, t);
        return peak / Dyn.FU;
    }

    /// <summary>Canonical air-relative velocity of a state.</summary>
    public double[] AirVelocity(ReadOnlySpan<double> x)
    {
        double w = Dyn.OmegaC;
        return [x[3] + w * x[1], x[4] - w * x[0], x[5]];
    }

    /// <summary>The target plane's normal turned about the spin axis (z) by <paramref name="turn"/>, radians, east positive.</summary>
    public double[] PlaneNormal(double turn)
    {
        double c = Math.Cos(turn), s = Math.Sin(turn);
        return [c * N0[0] - s * N0[1], s * N0[0] + c * N0[1], N0[2]];
    }

    /// <summary>The five TRUE insertion residuals, canonical: |r| - R, |v| - V, r.v - (r.v)*, n.r, n.v, with the plane turned by <paramref name="turn"/>.</summary>
    public void TerminalResidual(double[] x, double turn, Span<double> res)
    {
        double[] nh = PlaneNormal(turn);
        int o = (N - 1) * NX;
        double rx = x[o], ry = x[o + 1], rz = x[o + 2];
        double vx = x[o + 3], vy = x[o + 4], vz = x[o + 5];
        res[0] = Math.Sqrt(rx * rx + ry * ry + rz * rz) - RTarget;
        res[1] = Math.Sqrt(vx * vx + vy * vy + vz * vz) - VTarget;
        res[2] = rx * vx + ry * vy + rz * vz - RvTarget;
        res[3] = nh[0] * rx + nh[1] * ry + nh[2] * rz;
        res[4] = nh[0] * vx + nh[1] * vy + nh[2] * vz;
    }

    /// <summary>A booster's separation, SI, from a trajectory: position and velocity at the last node of <paramref name="stage"/>, and the time since lift-off, the burns up to it.</summary>
    public void Separation(int stage, double[] x, double[] sig, double[] r, double[] v, out double t)
    {
        int o = Ends[stage] * NX;
        for (int i = 0; i < 3; i++)
        {
            r[i] = x[o + i] * Dyn.LU;
            v[i] = x[o + 3 + i] * Dyn.VU;
        }
        t = 0.0;
        for (int s = 0; s <= stage; s++)
            t += sig[s] * Dyn.TU;
    }

    /// <summary>Each booster's need at a trajectory's separations (<see cref="Needs"/>), with its slopes when <paramref name="gradient"/>; <paramref name="impulses"/> warm-starts each from an earlier answer, or null.</summary>
    public BoostbackOracle.Need[] EvaluateNeeds(double[] x, double[] sig, BoostbackOracle.Need[]? impulses, bool gradient)
    {
        var needs = new BoostbackOracle.Need[Needs.Length];
        double[] r = new double[3], v = new double[3];
        for (int j = 0; j < Needs.Length; j++)
        {
            Separation(Reserves[Needs[j].Reserve].Stage, x, sig, r, v, out double t);
            double[]? warm = impulses != null && j < impulses.Length && impulses[j].Ok ? impulses[j].Impulse : null;
            needs[j] = Needs[j].Oracle.Evaluate(r, v, t, warm, gradient);
        }
        return needs;
    }

    public static double Norm3(ReadOnlySpan<double> v) => Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

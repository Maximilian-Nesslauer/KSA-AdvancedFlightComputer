namespace AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;

/// <summary>What the flight through the air above orbital speed has to end in.</summary>
public enum FastGoal
{
    /// <summary>Slower than an orbit, inside the air, with the site in reach of <see cref="EntryPlanner"/>.</summary>
    Land,
    /// <summary>Out of the air again on an orbit with the apoapsis asked for.</summary>
    Orbit,
}

/// <summary>
/// ENTRY ABOVE ORBITAL SPEED, and passes through the air. <see cref="EntryPlanner"/> needs a craft that falls when it does nothing. Faster than an orbit the craft climbs out instead, so the lift has to hold it down, and the planner's energy domain has no plan for that.
///
/// This is a numerical predictor-corrector. It flies the rest of the pass many times on the model, in inertial axes with the air turning with the body, and takes the best of a small family of bank profiles:
///  BEFORE THE PULL-OUT one bank, <see cref="Command.EntryBankDeg"/>, which sets how deep the craft dips and so the load.
///  AFTER IT, to land: the bank that holds a flight path angle, <see cref="Command.PathDeg"/>, near level. Lift down above orbital speed, lift up below it. A path that climbs a little stretches the range.
///  AFTER IT, to an orbit: the height held down to a speed, <see cref="Command.HoldMs"/>, and then one bank, <see cref="Command.ExitBankDeg"/>. A longer hold or more lift down comes out slower.
/// First the craft has to stay in (or come out captured), then keep its load and heating limits, then end where it is asked. The side of the bank is not predicted: reversals keep the track on the site, and their turns cancel.
///
/// <see cref="Solve"/> is pure, so it can run on a worker. <see cref="Step"/> flies the last command, once per guidance step.
/// </summary>
public sealed class FastEntry
{
    /// <summary>Inertial speed squared over that of a circular orbit: above the first, seen at the top of the air, this guidance takes the entry, and below the second the planner takes it over.</summary>
    public const double TakeRatio = 1.08, LeaveRatio = 0.97;

    /// <summary>Below this ratio the planner takes the craft with or without a plan.</summary>
    public const double LastRatio = 0.6;

    /// <summary>What to fly between orbital speed and the first plan of the planner: a shallow way down, on the side it has.</summary>
    public static readonly Command Waiting = new() { EntryBankDeg = 0.0, PathDeg = -0.3 };

    /// <summary>The state in planet-centred axes that do not turn, m and m/s, and the spin of the body in them, rad/s.</summary>
    public readonly record struct State(double X, double Y, double Z, double Vx, double Vy, double Vz, double Wx, double Wy, double Wz)
    {
        public double R => Math.Sqrt(X * X + Y * Y + Z * Z);
        public double Speed => Math.Sqrt(Vx * Vx + Vy * Vy + Vz * Vz);
        public double SinkRate => (X * Vx + Y * Vy + Z * Vz) / R;
    }

    /// <summary>What to fly for.</summary>
    /// <param name="Site">Direction of the site now, a unit vector in the axes of the state.</param>
    /// <param name="ApoapsisM">The apoapsis radius to leave the air with, m.</param>
    /// <param name="Pass">One of many passes: the lift is used only against coming out too low.</param>
    public readonly record struct Aim(FastGoal Goal, double SiteX = 1.0, double SiteY = 0.0, double SiteZ = 0.0, double ApoapsisM = 0.0, bool Pass = false)
    {
        /// <summary>The energy to leave the air with, m^2/s^2, in place of the apoapsis. Above 0 the craft leaves the body. NaN without one.</summary>
        public double EnergyJ { get; init; } = double.NaN;
        /// <summary>The normal of the plane to leave in, in the axes of the state, a unit vector. Zero takes the plane as it comes.</summary>
        public double Nx { get; init; }
        public double Ny { get; init; }
        public double Nz { get; init; }
        /// <summary>The direction to go far from the body, in the axes of the state, a unit vector in the plane above. Zero takes the turn as it comes.</summary>
        public double Fx { get; init; }
        public double Fy { get; init; }
        public double Fz { get; init; }
        public bool Turns => ToEnergy && EnergyJ > 0.0 && (Fx != 0.0 || Fy != 0.0 || Fz != 0.0);
        public bool HoldsPlane => Nx != 0.0 || Ny != 0.0 || Nz != 0.0;
        public bool ToEnergy => Goal == FastGoal.Orbit && double.IsFinite(EnergyJ);
    }

    /// <summary>The share of the lift that a prediction may point down to hold a path. The rest is for air and lift that are not as the model has them.</summary>
    const double DownShare = 0.8;

    /// <summary>The drag the glide after the first dip keeps, m/s^2, so there is air to hold it.</summary>
    const double LeastDrag = 2.0;

    /// <summary>What a wrong turn counts against a wrong speed far away.</summary>
    const double TurnShare = 0.5;

    /// <summary>The heading error a reversal waits for, deg. Lift that points down turns the track slowly, so it is less than the planner's.</summary>
    const double BandDeg = 2.5;

    public enum Ending { Landing, Exit, Ground, TimeOut }

    /// <summary>A profile, and how the model says it ends.</summary>
    public sealed class Command
    {
        public double EntryBankDeg { get; init; } = 90.0;
        /// <summary>The sink rate, m/s, at which the path takes over from the entry bank, so the roll is under way at the bottom of the dip.</summary>
        public double SinkMs { get; init; }
        public double PathDeg { get; init; }
        public double ExitBankDeg { get; init; } = 90.0;
        /// <summary>To an orbit: the speed against the stars down to which the craft holds its height before it rolls to <see cref="ExitBankDeg"/>, m/s. Infinite without a hold.</summary>
        public double HoldMs { get; init; } = double.PositiveInfinity;
        public Ending End { get; init; }
        public double Seconds { get; init; }
        public double MostG { get; init; }
        public double MostHeat { get; init; }
        /// <summary>Range to the site at the hand-over along the track, m, and the ranges that suit the planner there.</summary>
        public double RangeM { get; init; }
        public double NearM { get; init; } = double.NaN;
        public double FarM { get; init; } = double.NaN;
        /// <summary>Apoapsis radius after an exit, m, infinite when it escapes.</summary>
        public double ApoapsisM { get; init; }
        /// <summary>Energy after an exit, m^2/s^2.</summary>
        public double ExitJ { get; init; }
        /// <summary>To a plane: the angle of the way out from it, deg, positive to the side of its normal, as the craft flies now, and after a roll to the other side now.</summary>
        public double OffPlaneDeg { get; init; } = double.NaN;
        public double OtherOffDeg { get; init; } = double.NaN;
        /// <summary>To a plane: the side that ends nearer to it, or 0 to keep the one it has.</summary>
        public int TurnTo { get; init; }
        /// <summary>Energy and state for <see cref="EntryPlanner"/> at the hand-over, and the place and velocity there.</summary>
        public double E { get; init; }
        public double[] X { get; init; } = [];
        public State At { get; init; }
        /// <summary>The craft stays in the air, or comes out on a closed orbit.</summary>
        public bool Holds { get; init; }
        /// <summary>A roll to the other side now keeps the craft in and its load down.</summary>
        public bool CanReverse { get; init; }
        /// <summary>And inside its limits.</summary>
        public bool Ok { get; init; }
        public double SolveMs { get; init; }
    }

    // ---- flying ----

    /// <summary>The bank flown now, deg, signed: positive lifts to the right of the path. It turns through lift down as well as lift up.</summary>
    public double BankDeg { get; private set; }
    public int Side { get; private set; }
    /// <summary>The craft has passed the bottom of its first dip.</summary>
    public bool PulledOut { get; private set; }
    /// <summary>The craft has been in the air, and is out of it on the way up. A pass through very thin air never counts as pulled out.</summary>
    public bool Left { get; private set; }
    bool _entered;
    public bool Reversing { get; private set; }
    public double TargetDeg { get; private set; }

    /// <summary>Starts with the bank that the craft has.</summary>
    public FastEntry(double bankDeg = 0.0) => BankDeg = Math.IEEERemainder(bankDeg, 360.0);

    /// <summary>One guidance step: the bank for the command, with the side towards the site.</summary>
    /// <param name="headingError">The bearing of the site off the ground track, rad, positive to the left. NaN keeps the side.</param>
    public double Step(EntryModel model, EntryConfig cfg, in Aim aim, in State now, Command? command, double headingError, double dt)
    {
        if (command == null)
            return BankDeg;
        var air = Air.Of(model, now);
        PulledOut |= Pulled(cfg, air, command.SinkMs);
        _entered |= air.H < model.AtmosphereTop;
        Left = _entered && air.H >= model.AtmosphereTop && air.Climb > 0.0;
        double size = Bank(aim, command.EntryBankDeg, aim.Goal == FastGoal.Land ? command.PathDeg : command.ExitBankDeg, PulledOut, air, command.HoldMs);
        double band = Math.Min(BandDeg, cfg.ReversalBandDeg) * Math.PI / 180.0;
        int before = Side;
        if (Side == 0)
            Side = BankDeg != 0.0 ? Math.Sign(BankDeg) : headingError > 0.0 ? -1 : 1;
        // Not in the first dip, and after it only where the prediction flew the roll and found it inside the limits.
        if (PulledOut && command.CanReverse && !Reversing)
        {
            if (headingError > band)
                Side = -1;
            else if (headingError < -band)
                Side = 1;
        }
        if (aim.HoldsPlane && command.TurnTo != 0 && !Reversing)
            Side = command.TurnTo;
        Reversing |= before != 0 && Side != before;
        TargetDeg = Side * size;
        BankDeg = Turned(BankDeg, TargetDeg, cfg.RollRateDegS * Math.Max(0.0, dt));
        if (Reversing && Math.Abs(Math.IEEERemainder(BankDeg - TargetDeg, 360.0)) < 1.0)
            Reversing = false;
        return BankDeg;
    }

    // The short way round, which for a craft that holds itself down goes through lift down.
    static double Turned(double bank, double target, double most)
    {
        double left = Math.IEEERemainder(target - bank, 360.0);
        return Math.IEEERemainder(bank + Math.Clamp(left, -most, most), 360.0);
    }

    // ---- the profile ----

    /// <summary>The craft against the air.</summary>
    readonly record struct Air(double R, double H, double Climb, double Va, double SinPath, double CosPath, double Drag, double Lift, double Level, double Gravity)
    {
        /// <summary>The speed against the stars.</summary>
        public double Speed => Math.Sqrt(Math.Max(0.0, Level * R + Climb * Climb));

        public static Air Of(EntryModel m, in State s)
        {
            double r = s.R, climb = s.SinkRate, h = r - m.BodyRadius;
            double ax = s.Vx - (s.Wy * s.Z - s.Wz * s.Y), ay = s.Vy - (s.Wz * s.X - s.Wx * s.Z), az = s.Vz - (s.Wx * s.Y - s.Wy * s.X);
            double va = Math.Max(1.0, Math.Sqrt(ax * ax + ay * ay + az * az)), sin = Math.Clamp(climb / va, -1.0, 1.0);
            double drag = h < m.AtmosphereTop ? m.DragAccel(h, va) : 0.0, v2 = s.Vx * s.Vx + s.Vy * s.Vy + s.Vz * s.Vz;
            return new Air(r, h, climb, va, sin, Math.Sqrt(1.0 - sin * sin), drag, drag > 0.0 ? drag * m.Ld(m.Mach(h, va)) : 0.0, (v2 - climb * climb) / r, m.Mu / (r * r));
        }
    }

    // Near level flight at the bottom of a dip counts only where the air can turn the path.
    static bool Pulled(EntryConfig cfg, in Air a, double sink) => a.Climb >= -sink && a.Drag > cfg.PlanStartDrag;

    static double Bank(in Aim aim, double entryBank, double after, bool pulled, in Air a, double hold, double most = 1.0)
    {
        if (!pulled)
            return entryBank;
        if (aim.Goal == FastGoal.Orbit)
        {
            if (a.Speed <= hold)
                return after;
            after = 0.0;
        }
        // The time the climb is brought to what the path asks for, s.
        const double Settle = 12.0;
        double up = (a.Va * Math.Sin(after * Math.PI / 180.0) - a.Climb) / Settle + a.Gravity - a.Level + a.Drag * a.SinPath;
        return Math.Acos(Math.Clamp(up / Math.Max(1e-6, a.Lift * a.CosPath), -most, 1.0)) * 180.0 / Math.PI;
    }

    readonly record struct Flown(Ending End, double Seconds, double MostG, double MostHeat, double Range, double Apoapsis, double Energy, State At, double LeastDrag = 0.0);

    /// <param name="sideways">Counts the side force too, which the search leaves out because reversals cancel it.</param>
    static State Rate(EntryModel m, in State s, double bankDeg, bool sideways = false)
    {
        double r = s.R, g = -m.Mu / (r * r * r), h = r - m.BodyRadius;
        double x = g * s.X, y = g * s.Y, z = g * s.Z;
        if (h < m.AtmosphereTop)
        {
            double ax = s.Vx - (s.Wy * s.Z - s.Wz * s.Y), ay = s.Vy - (s.Wz * s.X - s.Wx * s.Z), az = s.Vz - (s.Wx * s.Y - s.Wy * s.X);
            double va = Math.Max(1.0, Math.Sqrt(ax * ax + ay * ay + az * az)), drag = m.DragAccel(h, va), lift = drag * m.Ld(m.Mach(h, va)) * Math.Cos(bankDeg * Math.PI / 180.0);
            double vx = ax / va, vy = ay / va, vz = az / va, dot = (s.X * vx + s.Y * vy + s.Z * vz) / r;
            double ux = s.X / r - dot * vx, uy = s.Y / r - dot * vy, uz = s.Z / r - dot * vz, l = Math.Max(1e-9, Math.Sqrt(ux * ux + uy * uy + uz * uz));
            x += -drag * vx + lift * ux / l;
            y += -drag * vy + lift * uy / l;
            z += -drag * vz + lift * uz / l;
            if (sideways)
            {
                // To the right of the path: along it, crossed with the lift up.
                double push = drag * m.Ld(m.Mach(h, va)) * Math.Sin(bankDeg * Math.PI / 180.0) / l;
                x += push * (vy * uz - vz * uy);
                y += push * (vz * ux - vx * uz);
                z += push * (vx * uy - vy * ux);
            }
        }
        return new State(s.Vx, s.Vy, s.Vz, x, y, z, 0.0, 0.0, 0.0);
    }

    static State Add(in State s, in State d, double t)
        => s with { X = s.X + t * d.X, Y = s.Y + t * d.Y, Z = s.Z + t * d.Z, Vx = s.Vx + t * d.Vx, Vy = s.Vy + t * d.Vy, Vz = s.Vz + t * d.Vz };

    /// <summary>One step of the point mass at a bank, for the prediction and for tests.</summary>
    static State Advance(EntryModel m, in State s, double bank, double dt, bool sideways = false)
    {
        State a = Rate(m, s, bank, sideways), b = Rate(m, Add(s, a, 0.5 * dt), bank, sideways), c = Rate(m, Add(s, b, 0.5 * dt), bank, sideways), d = Rate(m, Add(s, c, dt), bank, sideways);
        return Add(Add(Add(Add(s, a, dt / 6.0), b, dt / 3.0), c, dt / 3.0), d, dt / 6.0);
    }

    /// <summary>The apoapsis radius of a state, m, infinite when it escapes.</summary>
    public static double Apoapsis(double mu, in State s)
    {
        double r = s.R, energy = 0.5 * s.Speed * s.Speed - mu / r, level2 = s.Speed * s.Speed - s.SinkRate * s.SinkRate;
        if (energy >= 0.0)
            return double.PositiveInfinity;
        double a = -mu / (2.0 * energy);
        return a * (1.0 + Math.Sqrt(Math.Max(0.0, 1.0 - r * r * level2 / (mu * a))));
    }

    /// <summary>The energy of a state, m^2/s^2, from the body far away.</summary>
    public static double EnergyOf(double mu, in State s) => 0.5 * s.Speed * s.Speed - mu / s.R;

    /// <summary>The angle of a way out from a plane, deg, positive to the side of its normal: of the direction far away when the craft leaves the body, or of the path here.</summary>
    public static double OffPlane(double mu, in State s, in Aim aim)
    {
        (double dx, double dy, double dz) = Away(mu, s);
        return Math.Asin(Math.Clamp(dx * aim.Nx + dy * aim.Ny + dz * aim.Nz, -1.0, 1.0)) * 180.0 / Math.PI;
    }

    /// <summary>How far the way out turns past the direction asked for, in the plane of the aim, deg.</summary>
    public static double OffTurn(double mu, in State s, in Aim aim)
    {
        (double dx, double dy, double dz) = Away(mu, s);
        double along = dx * aim.Fx + dy * aim.Fy + dz * aim.Fz;
        // On from the direction, about the normal.
        double on = dx * (aim.Ny * aim.Fz - aim.Nz * aim.Fy) + dy * (aim.Nz * aim.Fx - aim.Nx * aim.Fz) + dz * (aim.Nx * aim.Fy - aim.Ny * aim.Fx);
        return Math.Atan2(on, along) * 180.0 / Math.PI;
    }

    // The direction far away when the craft leaves the body, or of the path here.
    static (double X, double Y, double Z) Away(double mu, in State s)
    {
        double r = s.R, energy = EnergyOf(mu, s), dx = s.Vx, dy = s.Vy, dz = s.Vz;
        if (energy > 0.0)
        {
            // Through the eccentricity vector to the asymptote.
            double hx = s.Y * s.Vz - s.Z * s.Vy, hy = s.Z * s.Vx - s.X * s.Vz, hz = s.X * s.Vy - s.Y * s.Vx, h2 = hx * hx + hy * hy + hz * hz;
            double ex = (s.Vy * hz - s.Vz * hy) / mu - s.X / r, ey = (s.Vz * hx - s.Vx * hz) / mu - s.Y / r, ez = (s.Vx * hy - s.Vy * hx) / mu - s.Z / r;
            double e2 = ex * ex + ey * ey + ez * ez, b = Math.Sqrt(Math.Max(0.0, e2 - 1.0)) / Math.Sqrt(h2);
            // cos of the way out is -1/e off the periapsis, on the side the craft moves to.
            (dx, dy, dz) = (-ex + b * (hy * ez - hz * ey), -ey + b * (hz * ex - hx * ez), -ez + b * (hx * ey - hy * ex));
        }
        double l = Math.Max(1e-12, Math.Sqrt(dx * dx + dy * dy + dz * dz));
        return (dx / l, dy / l, dz / l);
    }

    /// <summary>Inertial speed squared at the top of the air, or here inside it, over that of a circular orbit there.</summary>
    public static double SpeedRatio(EntryModel m, in State s)
    {
        double r = s.R, at = Math.Min(r, m.BodyRadius + m.AtmosphereTop);
        return (s.Speed * s.Speed + 2.0 * m.Mu * (1.0 / at - 1.0 / r)) * at / m.Mu;
    }

    static Flown Fly(EntryModel m, EntryConfig cfg, in Aim aim, State s, double bank, int side, bool pulled, double entryBank, double sink, double after, double hold, bool sideways = false)
    {
        const double Longest = 6000.0;
        double t = 0.0, g = 0.0, heat = 0.0, least = double.PositiveInfinity, top = m.BodyRadius + m.AtmosphereTop, bankNow = bank;
        while (t < Longest)
        {
            var a = Air.Of(m, s);
            pulled |= Pulled(cfg, a, sink);
            if (a.Drag > 0.0)
            {
                g = Math.Max(g, Math.Sqrt(a.Drag * a.Drag + a.Lift * a.Lift) / EntryModel.StandardGravity);
                heat = Math.Max(heat, m.HeatingRate(a.H, a.Va));
            }
            if (s.R > top && a.Climb > 0.0)
                return new Flown(Ending.Exit, t, g, heat, 0.0, Apoapsis(m.Mu, s), 0.0, s);
            if (a.H < cfg.AltitudeFloor)
                return new Flown(Ending.Ground, t, g, heat, 0.0, 0.0, 0.0, s);
            if (aim.Goal == FastGoal.Land && pulled && SpeedRatio(m, s) < LeaveRatio)
            {
                double rn = a.R / m.BodyRadius, vn = a.Va / m.SpeedUnit;
                return new Flown(Ending.Landing, t, g, heat, RangeTo(aim, s, t), 0.0, EntryDynamics.Energy(rn, vn), s, least);
            }
            if (pulled)
                least = Math.Min(least, a.Drag);
            double dt = a.H > m.AtmosphereTop ? 5.0 : a.Drag < 0.1 ? 2.0 : 1.0;
            bankNow = Turned(bankNow, side * Bank(aim, entryBank, after, pulled, a, hold, DownShare), cfg.RollRateDegS * dt);
            s = Advance(m, s, bankNow, dt, sideways);
            t += dt;
        }
        return new Flown(Ending.TimeOut, t, g, heat, 0.0, Apoapsis(m.Mu, s), 0.0, s);
    }

    /// <summary>Range along the ground track to the site, which has turned with the body for a time, m per m of radius. Up to three quarters of the globe ahead, or a quarter behind.</summary>
    static double RangeTo(in Aim aim, in State s, double seconds)
    {
        double w = Math.Sqrt(s.Wx * s.Wx + s.Wy * s.Wy + s.Wz * s.Wz), x = aim.SiteX, y = aim.SiteY, z = aim.SiteZ;
        if (w > 0.0)
        {
            double kx = s.Wx / w, ky = s.Wy / w, kz = s.Wz / w, c = Math.Cos(w * seconds), n = Math.Sin(w * seconds), k = (kx * x + ky * y + kz * z) * (1.0 - c);
            (x, y, z) = (x * c + (ky * z - kz * y) * n + kx * k, y * c + (kz * x - kx * z) * n + ky * k, z * c + (kx * y - ky * x) * n + kz * k);
        }
        double r = s.R, ux = s.X / r, uy = s.Y / r, uz = s.Z / r;
        double ax = s.Vx - (s.Wy * s.Z - s.Wz * s.Y), ay = s.Vy - (s.Wz * s.X - s.Wx * s.Z), az = s.Vz - (s.Wx * s.Y - s.Wy * s.X), dot = ax * ux + ay * uy + az * uz;
        double hx = ax - dot * ux, hy = ay - dot * uy, hz = az - dot * uz, l = Math.Max(1e-9, Math.Sqrt(hx * hx + hy * hy + hz * hz));
        double range = Math.Atan2((x * hx + y * hy + z * hz) / l, x * ux + y * uy + z * uz);
        return range < -0.5 * Math.PI ? range + 2.0 * Math.PI : range;
    }

    // ---- the search ----

    /// <summary>Finds the profile from a state. Pure: safe on a worker.</summary>
    /// <param name="bankDeg">The bank flown now.</param>
    /// <param name="side"><see cref="Side"/>.</param>
    /// <param name="pulled"><see cref="PulledOut"/>.</param>
    /// <param name="last">The command flown now. A new one has to be better to replace it.</param>
    public static Command Solve(EntryModel model, EntryConfig cfg, Aim aim, State now, double bankDeg, int side, bool pulled, Command? last, CancellationToken stop = default)
    {
        var clock = System.Diagnostics.Stopwatch.StartNew();
        (double Near, double Far) reach = last != null ? (last.NearM, last.FarM) : (double.NaN, double.NaN);
        (double Cost, double Entry, double Sink, double After, Flown F) best = (double.PositiveInfinity, 90.0, 0.0, 0.0, default);
        double loadLimit = cfg.LoadFactorMax > 0.0 ? cfg.LoadFactorMax : double.PositiveInfinity, heatLimit = cfg.HeatingRateMax > 0.0 ? cfg.HeatingRateMax : double.PositiveInfinity;
        double r0 = model.BodyRadius;
        if (side == 0)
            side = bankDeg < 0.0 ? -1 : 1;

        // On the way to an orbit one number sets how much speed the air takes. Up to ExitDeg it is the bank after the dip. Above it the craft holds its height down to a lower and lower speed, and then rolls to ExitDeg, which leaves it bank both ways to correct with.
        const double ExitDeg = 60.0;
        double floor = Math.Sqrt(LeaveRatio * model.Mu / (r0 + 0.6 * model.AtmosphereTop)), fastest = Math.Max(now.Speed, 1.05 * floor);
        // One of many passes needs no hold, and after the hold only the bank is left.
        bool holding = aim.Goal == FastGoal.Orbit && !aim.Pass && !(pulled && last != null && now.Speed <= last.HoldMs);
        (double Bank, double Hold) Out(double after)
            => !holding || after <= ExitDeg ? (after, double.PositiveInfinity) : (ExitDeg, fastest - (after - ExitDeg) / (180.0 - ExitDeg) * (fastest - floor));
        double lastAfter = last == null ? 90.0 : aim.Goal == FastGoal.Land ? last.PathDeg
            : holding && double.IsFinite(last.HoldMs) ? Math.Clamp(ExitDeg + (180.0 - ExitDeg) * (fastest - last.HoldMs) / (fastest - floor), ExitDeg, 180.0) : last.ExitBankDeg;

        // How far a pass that skips out is from staying: the less energy it leaves with, the better.
        double Energy(in Flown f) => 1e3 * (1.0 + (0.5 * f.At.Speed * f.At.Speed - model.Mu / f.At.R) * r0 / model.Mu);

        double Cost(double entry, double after, in Flown f)
        {
            // Out of reach of everything first, by how far, so the search still finds its way back.
            double cost = Math.Max(0.0, f.MostG / loadLimit - 0.95) * 200.0 + Math.Max(0.0, f.MostHeat / heatLimit - 0.98) * 100.0;
            if (aim.Goal == FastGoal.Land)
            {
                if (f.End != Ending.Landing)
                    cost += 1e4 + (f.End == Ending.Exit ? Energy(f) : 0.0);
                else
                    // Up in thin air the lift holds nothing, and the planner has no plan from there: a far site is better missed.
                    cost += 50.0 * Math.Max(0.0, 1.0 - f.LeastDrag / LeastDrag);
                if (f.End == Ending.Landing && double.IsFinite(reach.Near))
                    // Inside the reach of the planner any range does. A little for the middle, so the command does not wander.
                    cost += (Math.Max(0.0, reach.Near - f.Range * r0) + Math.Max(0.0, f.Range * r0 - reach.Far)) / 200e3
                          + 0.5 * Math.Abs(f.Range * r0 - 0.5 * (reach.Near + reach.Far)) / (reach.Far - reach.Near) + 0.2 * Math.Abs(after);
            }
            else if (f.End != Ending.Exit)
                cost += 1e4;
            else if (aim.ToEnergy)
            {
                double energy = EnergyOf(model.Mu, f.At), miss = Math.Abs(energy - aim.EnergyJ);
                // A wrong turn is a wrong velocity far away, as a wrong speed is. The speed comes first, because all of the turn may be out of reach.
                if (aim.Turns)
                    miss += TurnShare * 2.0 * aim.EnergyJ * Math.Abs(OffTurn(model.Mu, f.At, aim)) * Math.PI / 180.0;
                cost += 500.0 * miss * r0 / model.Mu;
            }
            else if (double.IsInfinity(f.Apoapsis))
                cost += 5e3 + Energy(f);
            else
            {
                double off = (f.Apoapsis - aim.ApoapsisM) / (aim.ApoapsisM - r0);
                // A pass that comes out higher is one of many.
                cost += aim.Pass && off > 0.0 ? Math.Abs(after - 90.0) / 90.0 : 100.0 * Math.Abs(off);
            }
            if (last != null)
                cost += 0.05 * (pulled ? 0.0 : Math.Abs(entry - last.EntryBankDeg) / 90.0) + 0.05 * (aim.Goal == FastGoal.Land ? Math.Abs(after - lastAfter) : Math.Abs(after - lastAfter) / 90.0);
            return cost;
        }

        void Try(double entry, double sink, double after)
        {
            stop.ThrowIfCancellationRequested();
            (double exit, double hold) = Out(after);
            Flown f = Fly(model, cfg, aim, now, bankDeg, side, pulled, entry, sink, exit, hold);
            double cost = Cost(entry, after, f);
            if (cost < best.Cost)
                best = (cost, entry, sink, after, f);
        }

        void Search()
        {
            best = best with { Cost = double.PositiveInfinity };
            bool land = aim.Goal == FastGoal.Land;
            double low = land ? -1.5 : 0.0, high = land ? 1.5 : 180.0, stepA = 20.0, stepB = land ? 0.5 : 20.0, stepC = 80.0;
            if (last != null)
                Try(last.EntryBankDeg, last.SinkMs, lastAfter);
            // An orbit has one best way out: with a flight that comes close to it, near it is enough. The way through the air is long, and all of the grid would take a second.
            bool near = !land && best.F.End == Ending.Exit && best.Cost < 30.0;
            if (near)
                (stepA, stepB, stepC) = (10.0, 10.0, 40.0);
            for (double a = pulled ? 180.0 : 0.0; a <= 180.0 && !near; a += stepA)
                for (double b = low; b <= high + 1e-9; b += stepB)
                    for (double c = 0.0; c <= (pulled ? 0.0 : 2.0 * stepC); c += stepC)
                        Try(a, c, b);
            // Closer and closer around the best.
            for (int i = 0; i < 6; i++)
            {
                (stepA, stepB, stepC) = (0.5 * stepA, 0.5 * stepB, 0.5 * stepC);
                (double a, double b, double c) = (best.Entry, best.After, best.Sink);
                for (int j = pulled ? 0 : -1; j <= (pulled ? 0 : 1); j++)
                    for (int k = -1; k <= 1; k++)
                        if (j != 0 || k != 0)
                            Try(Math.Clamp(a + j * stepA, 0.0, 180.0), best.Sink, Math.Clamp(b + k * stepB, low, high));
                if (!pulled)
                {
                    Try(best.Entry, c + stepC, best.After);
                    Try(best.Entry, Math.Max(0.0, c - stepC), best.After);
                }
            }
        }

        if (aim.Goal == FastGoal.Land && double.IsNaN(reach.Near))
        {
            // First any way that holds, to see where the planner can take the craft from there.
            Search();
            if (best.F.End == Ending.Landing)
                reach = Reach(model, cfg, best.F, reach);
        }
        Search();
        Flown end = best.F;
        if (aim.Goal == FastGoal.Land && end.End == Ending.Landing)
            reach = Reach(model, cfg, end, reach);
        bool holds = aim.Goal == FastGoal.Land ? end.End == Ending.Landing : end.End == Ending.Exit && (aim.ToEnergy || double.IsFinite(end.Apoapsis));
        bool reverse = false;
        if (pulled && holds)
        {
            Flown other = Fly(model, cfg, aim, now, bankDeg, -side, true, best.Entry, best.Sink, Out(best.After).Bank, Out(best.After).Hold);
            // For the planner the craft has to be back on its path when it slows below an orbit.
            bool settled = aim.Goal == FastGoal.Orbit || Math.Abs(other.At.SinkRate / other.At.Speed - end.At.SinkRate / end.At.Speed) < 0.004;
            reverse = settled && other.End == end.End && other.MostG <= Math.Max(0.97 * loadLimit, 1.01 * end.MostG) && other.MostHeat <= Math.Max(heatLimit, 1.01 * end.MostHeat);
        }
        (double off, double otherOff, int turnTo) = (double.NaN, double.NaN, 0);
        if (aim.HoldsPlane && end.End == Ending.Exit)
        {
            // The side force turns the plane all the way. One roll to the other side takes the turn back out, when it is made at the right time.
            (double exit, double hold) = Out(best.After);
            Flown here = Fly(model, cfg, aim, now, bankDeg, side, pulled, best.Entry, best.Sink, exit, hold, sideways: true);
            off = OffPlane(model.Mu, here.At, aim);
            // The way out on the other side is another one, because the roll itself takes time in the air.
            double Missed(in Flown f)
            {
                double energy = EnergyOf(model.Mu, f.At), far = Math.Sqrt(Math.Max(energy, 0.0) * 2.0), slow = 0.3 * Math.Sqrt(model.Mu / r0);
                double want = aim.ToEnergy ? aim.EnergyJ : -model.Mu / (aim.ApoapsisM + r0);
                return Math.Abs(energy - want) / Math.Max(far, slow) + Math.Abs(OffPlane(model.Mu, f.At, aim)) * Math.PI / 180.0 * Math.Max(far, slow);
            }
            (double Miss, double After, Flown F) other = (double.PositiveInfinity, best.After, default);
            void Roll(double after)
            {
                stop.ThrowIfCancellationRequested();
                (double exit, double hold) = Out(after);
                Flown f = Fly(model, cfg, aim, now, bankDeg, -side, pulled, best.Entry, best.Sink, exit, hold, sideways: true);
                if (f.End != Ending.Exit || f.MostG > Math.Max(0.97 * loadLimit, 1.01 * end.MostG) || f.MostHeat > Math.Max(heatLimit, 1.01 * end.MostHeat))
                    return;
                double miss = Missed(f);
                if (miss < other.Miss)
                    other = (miss, after, f);
            }
            if (Math.Abs(off) > 0.3)
            {
                Roll(best.After);
                for (double step = 40.0; step > 1.0; step *= 0.5)
                {
                    double middle = other.After;
                    Roll(Math.Clamp(middle - step, 0.0, 180.0));
                    Roll(Math.Clamp(middle + step, 0.0, 180.0));
                }
            }
            if (double.IsFinite(other.Miss))
            {
                otherOff = OffPlane(model.Mu, other.F.At, aim);
                // Wait while the roll would overshoot: that share shrinks as the air is left behind. And only for a clear gain, so it does not roll to and fro, and never for more speed than the plane is worth.
                if ((off * otherOff > 0.0 || Math.Abs(otherOff) < 0.25) && other.Miss < 0.7 * Missed(here) - 5.0)
                    turnTo = -side;
            }
        }
        return new Command
        {
            CanReverse = reverse, ExitJ = end.End == Ending.Exit ? EnergyOf(model.Mu, end.At) : 0.0, OffPlaneDeg = off, OtherOffDeg = otherOff, TurnTo = turnTo,
            EntryBankDeg = best.Entry,
            SinkMs = best.Sink,
            PathDeg = aim.Goal == FastGoal.Land ? best.After : 0.0,
            ExitBankDeg = aim.Goal == FastGoal.Orbit ? Out(best.After).Bank : 90.0,
            HoldMs = Out(best.After).Hold,
            End = end.End, Seconds = end.Seconds, MostG = end.MostG, MostHeat = end.MostHeat, RangeM = end.Range * r0, NearM = reach.Near, FarM = reach.Far, ApoapsisM = end.Apoapsis,
            E = end.Energy, X = end.End == Ending.Landing ? Longitudinal(model, end) : [], At = end.At,
            Holds = holds, Ok = holds && end.MostG <= loadLimit && end.MostHeat <= heatLimit, SolveMs = clock.Elapsed.TotalMilliseconds,
        };
    }

    static double[] Longitudinal(EntryModel m, in Flown f)
    {
        var a = Air.Of(m, f.At);
        return [a.R / m.BodyRadius, Math.Asin(a.SinPath), f.Range];
    }

    static (double, double) Reach(EntryModel m, EntryConfig cfg, in Flown f, (double, double) before)
        => Reach(m, cfg, f.Energy, 0.2) is var (near, far) && double.IsFinite(near) ? (near, far) : before;

    /// <summary>The ranges that suit <see cref="EntryPlanner"/> from a state, m: its corridor, less a share of it on both sides. NaN without one.</summary>
    static (double Near, double Far) Reach(EntryModel m, EntryConfig cfg, double e, double margin)
    {
        (double near, double far) = EntryPlanner.Corridor(m, cfg, e);
        // Just below orbital speed a glide goes on almost for ever.
        far = Math.Min(far, near + 0.5 * m.BodyRadius);
        double off = margin * (far - near);
        return double.IsFinite(off) && off > 0.0 ? (near + off, far - off) : (double.NaN, double.NaN);
    }

    /// <summary>How far the aim has to move along the track, rad, for <see cref="EntryPlanner"/> to have a plan inside the limits from the hand-over: 0 for a site in reach, positive for one too close.</summary>
    public static double AimShift(EntryModel m, EntryConfig cfg, double e, double rangeRad)
    {
        (double near, double far) = Reach(m, cfg, e, 0.05);
        double range = rangeRad * m.BodyRadius;
        if (double.IsNaN(near) || (range >= near && range <= far))
            return 0.0;
        // Well inside, where the planner has room to work.
        (double nearer, double farther) = Reach(m, cfg, e, 0.2);
        return ((range < near ? nearer : farther) - range) / m.BodyRadius;
    }
}

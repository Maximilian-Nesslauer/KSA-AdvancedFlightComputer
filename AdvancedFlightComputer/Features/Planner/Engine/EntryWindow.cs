using System;
using System.Collections.Concurrent;
using System.Text.Json.Serialization;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The craft in the air of a body, as the entry needs it.</summary>
/// <param name="Ballistic">Mass over drag area, kg/m^2.</param>
/// <param name="LiftToDrag">Lift over drag in the entry attitude.</param>
/// <param name="MaxG">The most load to plan with, in g.</param>
/// <param name="MaxHeat">The heating that entry guidance tries to hold, kW/m^2, or 0 for none. More is a warning, and moves no window. The defaults are those of the guidance, also for a plan saved without them.</param>
/// <param name="Nose">Nose radius, m.</param>
[method: JsonConstructor]
public readonly record struct EntryCraft(double Ballistic, double LiftToDrag, double MaxG, double MaxHeat = 440.0, double Nose = 1.0);

/// <summary>The entry angles that work at one speed, deg below the horizon at the top of the air. The shallow one needs all the lift down to stay in, and the steep one all the lift up to keep the load.</summary>
/// <param name="GlideDeg">The way over the ground from the top of the air to the end, deg of arc.</param>
public readonly record struct EntryAngles(double Shallow, double Steep, double GlideDeg)
{
    /// <summary>There is a window, and a craft can hit it.</summary>
    public bool Ok => Steep > Shallow + 0.05;
    /// <summary>A share of the width stays free on both sides.</summary>
    public const double Margin = 0.15;
    public double Low => Shallow + Margin * (Steep - Shallow);
    public double High => Steep - Margin * (Steep - Shallow);
    public double Middle => 0.5 * (Shallow + Steep);
}

/// <summary>The air of a body, and the entry windows found in it so far, one for each craft. Safe on any thread.</summary>
public sealed class EntryAir
{
    private readonly double[] _logDensity;
    private readonly ConcurrentDictionary<EntryCraft, EntryWindow> _windows = new();

    internal double Mu { get; }
    internal double Radius { get; }
    /// <summary>Altitude of the top, km.</summary>
    internal double Top { get; }

    /// <param name="density">Density in kg/m^3 at an altitude in km. Read here only.</param>
    public EntryAir(double mu, double radius, double top, Func<double, double> density)
    {
        (Mu, Radius, Top) = (mu, radius, top);
        _logDensity = new double[Math.Clamp((int)Math.Ceiling(top), 50, 2000) + 1];
        for (int i = 0; i < _logDensity.Length; i++)
            _logDensity[i] = Math.Log(Math.Max(1e-30, density(top * i / (_logDensity.Length - 1.0))));
    }

    public double Density(double h)
    {
        double x = Math.Clamp(h / Top, 0.0, 1.0) * (_logDensity.Length - 1.0);
        int i = Math.Min((int)x, _logDensity.Length - 2);
        return Math.Exp(_logDensity[i] + (x - i) * (_logDensity[i + 1] - _logDensity[i]));
    }

    private readonly ConcurrentDictionary<(double Dip, double Ap, double FinalAp), (double Dv, double Pe)> _trims = new();

    /// <summary>How far the periapsis of drag passes may be off before a burn puts it back, km. A few km decide how deep the air is.</summary>
    internal static double Slack(double top) => Math.Max(0.5, 0.02 * top);

    /// <summary>What it takes to keep the periapsis of drag passes at its height while they lower the apoapsis, m/s, and the periapsis at the end. Altitudes in km. The mass and the area of the craft only change how
    /// many passes there are, and not where they lead.</summary>
    public (double Dv, double Pe) Trims(double dip, double ap, double finalAp) => _trims.GetOrAdd((dip, ap, finalAp), key =>
    {
        const double Step = 0.02;
        double dv = 0.0, rp = Radius + key.Dip, ra = Radius + key.Ap, end = Radius + Math.Max(key.FinalAp, key.Dip), at = rp;
        while (ra > end * (1.0 + 1e-6) && rp < Radius + Top)
        {
            double was = ra, wanted = Math.Max(end, ra * (1.0 - Step));
            (double pe, double least) = After(rp, ra);
            // The changes of both ends keep their ratio over a small step.
            (rp, ra) = (rp + (pe - rp) * (ra - wanted) / (ra - least), wanted);
            if (Math.Abs(rp - at) > Slack(Top) && ra > end)
            {
                double Speed(double other) => Math.Sqrt(2.0 * Mu * other / (ra * (ra + other)));
                dv += 1000.0 * Math.Abs(Speed(at) - Speed(rp));
                rp = at;
            }
            if (!(ra < was))
                break;
        }
        return (dv, rp - Radius);
    });

    // The periapsis and the apoapsis after a pass so weak that only the ratio of their changes counts.
    private (double Pe, double Ap) After(double rp, double ra)
    {
        const int Samples = 100;
        double e = (ra - rp) / (ra + rp), p = rp * (1.0 + e), h = Math.Sqrt(Mu * p), last = Acos((p / (Radius + Top) - 1.0) / Math.Max(e, 1e-9)), work = 0.0, turn = 0.0;
        for (int i = 0; i < Samples; i++)
        {
            double nu = last * (i + 0.5) / Samples, r = p / (1.0 + e * Math.Cos(nu)), v = Math.Sqrt(Mu * (2.0 / r - (1.0 - e * e) / p)), push = Density(r - Radius) * r * r;
            work += push * v * v * v;
            turn += push * v;
        }
        double share = 1e-6 / Math.Max(turn, 1e-300), energy = -Mu / (ra + rp) - share * work, after = h * (1.0 - share * turn), semi = -0.5 * Mu / energy, ec = Math.Sqrt(Math.Max(0.0, 1.0 - after * after / (Mu * semi)));
        return (semi * (1.0 - ec), semi * (1.0 + ec));
    }

    /// <summary>The heating limit and the nose do not change a window.</summary>
    public EntryWindow For(EntryCraft craft) => _windows.GetOrAdd(craft with { MaxHeat = 0.0, Nose = 1.0 }, c => new EntryWindow(this, c));
}

/// <summary>
/// Finds the entry angles of a craft at a body by flying it: a point mass in a plane, at one bank, through the air of the game. The body does not turn here. Safe on any thread.
/// </summary>
public sealed class EntryWindow
{
    private const double G0 = 9.80665e-3;
    private const double SpeedStep = 0.25;
    /// <summary>The roll of entry guidance, deg/s. From lift up to lift down takes it 36 s, about as long as the dip.</summary>
    private const double RollRate = 5.0;
    private readonly double _mu, _radius, _top;
    private readonly EntryAir _air;
    private readonly ConcurrentDictionary<(int Speed, int Orbit), EntryAngles> _known = new();

    public EntryCraft Craft { get; }

    internal EntryWindow(EntryAir air, EntryCraft craft) => (_air, _mu, _radius, _top, Craft) = (air, air.Mu, air.Radius, air.Top, craft);

    /// <summary>How the flight at one bank ends.</summary>
    /// <param name="Apoapsis">The apoapsis radius after an exit, km, infinite when it escapes, or 0 when it stays in the air.</param>
    /// <param name="Hits">It comes down to the ground before it is slow.</param>
    public readonly record struct Flight(double Apoapsis, double MostG, double RangeDeg, double Speed, bool Hits = false)
    {
        /// <summary>The climb at an exit, deg.</summary>
        public double ClimbDeg { get; init; }
        /// <summary>The peak heating with a nose of 1 m, kW/m^2.</summary>
        public double MostHeat { get; init; }
        public bool Stays => Apoapsis == 0.0 && !Hits;
    }

    private double Density(double h) => _air.Density(h);

    /// <summary>Heating at the stagnation point, kW/m^2, as EntryModel.HeatingRate of entry guidance has it (Sutton-Graves).</summary>
    /// <param name="density">kg/m^3.</param>
    /// <param name="speed">km/s.</param>
    /// <param name="nose">m.</param>
    public static double Heating(double density, double speed, double nose) => 1.7415e-4 * 1e6 * Math.Sqrt(density / nose) * speed * speed * speed;

    /// <summary>The peak heating with a nose of 1 m, kW/m^2, on a flight at the bank that comes out as asked: with an apoapsis at this radius, at the speed that <paramref name="leaves"/> km/s far out belongs to, or not at all.</summary>
    public double PeakHeat(double speed, double fpaDeg, double apoapsis = 0.0, double leaves = 0.0)
    {
        double want = leaves > 0.0 ? TopSpeed(leaves) : 0.0, bank = First(0.0, 180.0, q => Fly(speed, fpaDeg, q) is var f && (leaves > 0.0 ? Exit(f) <= want : f.Apoapsis <= apoapsis));
        return Fly(speed, fpaDeg, bank).MostHeat;
    }

    /// <summary>Flies from the top of the air. Speeds in km/s, angles in deg, the entry angle positive down.</summary>
    public Flight Fly(double speed, double fpaDeg, double bankDeg) => Fly(speed, fpaDeg, bankDeg, double.NegativeInfinity);

    /// <summary>The same down to orbital speed, with a roll that starts when the sink rate falls to <paramref name="sink"/>, km/s, and then holds the height.</summary>
    private Flight Fly(double speed, double fpaDeg, double bankDeg, double sink)
    {
        bool rolls = false;
        double r = _radius + _top, v = speed, g = -fpaDeg * Deg, range = 0.0, most = 0.0, hot = 0.0;
        double lift = Craft.LiftToDrag * Math.Cos(bankDeg * Deg), side = Math.Sqrt(1.0 + Craft.LiftToDrag * Craft.LiftToDrag), slow = 0.25 * Math.Sqrt(_mu / _radius);
        (double R, double V, double G, double S) Rate(double r0, double v0, double g0)
        {
            double drag = 0.5 * Density(r0 - _radius) * v0 * v0 * 1e3 / Craft.Ballistic, pull = _mu / (r0 * r0), sin = Math.Sin(g0), cos = Math.Cos(g0);
            return (v0 * sin, -drag - pull * sin, (lift * drag + (v0 * v0 / r0 - pull) * cos) / v0, v0 * cos / r0);
        }
        // The drag has the density in it already.
        Flight End(Flight f) => f with { MostHeat = Heating(hot * 2.0 * Craft.Ballistic / 1e3, 1.0, 1.0) };
        for (int i = 0; i < 12000; i++)
        {
            double drag = 0.5 * Density(r - _radius) * v * v * 1e3 / Craft.Ballistic;
            rolls |= v * Math.Sin(g) > -sink && drag > 1e-3 * G0;
            most = Math.Max(most, drag * side / G0);
            hot = Math.Max(hot, drag * v * v * v * v);
            // Short steps where the drag changes fast.
            double dt = Math.Clamp(1.5 / Math.Max(0.1, Math.Abs(v * Math.Sin(g))), 0.1, 2.0);
            if (rolls)
            {
                // The lift that takes the climb out in 12 s and holds the height then. Slower than an orbit the entry has made it.
                double up = -v * Math.Sin(g) / 12.0 + _mu / (r * r) - v * v / r, want = Math.Acos(Math.Clamp(up / Math.Max(1e-9, Craft.LiftToDrag * drag), -1.0, 1.0)) / Deg;
                bankDeg += Math.Clamp(want - bankDeg, -RollRate * dt, RollRate * dt);
                if (v * v * r < 0.97 * _mu)
                    break;
                lift = Craft.LiftToDrag * Math.Cos(bankDeg * Deg);
            }
            var a = Rate(r, v, g);
            var b = Rate(r + 0.5 * dt * a.R, v + 0.5 * dt * a.V, g + 0.5 * dt * a.G);
            var c = Rate(r + 0.5 * dt * b.R, v + 0.5 * dt * b.V, g + 0.5 * dt * b.G);
            var d = Rate(r + dt * c.R, v + dt * c.V, g + dt * c.G);
            r += dt / 6.0 * (a.R + 2.0 * b.R + 2.0 * c.R + d.R);
            v += dt / 6.0 * (a.V + 2.0 * b.V + 2.0 * c.V + d.V);
            g += dt / 6.0 * (a.G + 2.0 * b.G + 2.0 * c.G + d.G);
            range += dt / 6.0 * (a.S + 2.0 * b.S + 2.0 * c.S + d.S);
            if (r >= _radius + _top && g > 0.0)
            {
                double energy = v * v / 2.0 - _mu / r, h = r * v * Math.Cos(g);
                if (energy >= 0.0)
                    return End(new Flight(double.PositiveInfinity, most, range / Deg, v) { ClimbDeg = g / Deg });
                double semi = -_mu / (2.0 * energy);
                return End(new Flight(semi * (1.0 + Math.Sqrt(Math.Max(0.0, 1.0 - h * h / (_mu * semi)))), most, range / Deg, v) { ClimbDeg = g / Deg });
            }
            if (v < slow)
                break;
            if (r < _radius + 0.02 * _top)
                return End(new Flight(0.0, most, range / Deg, v, Hits: true));
        }
        return End(new Flight(0.0, most, range / Deg, v));
    }

    /// <summary>The angles for a landing at a speed at the top of the air, km/s.</summary>
    public EntryAngles At(double speed) => Between(speed, 0.0);

    /// <summary>The angles from which the lift can leave the air with an apoapsis at this radius, km.</summary>
    public EntryAngles ForOrbit(double speed, double apoapsis) => Between(speed, apoapsis);

    /// <summary>The speed at the top of the air from one far out, km/s.</summary>
    public double TopSpeed(double far) => Math.Sqrt(far * far + 2.0 * _mu / (_radius + _top));

    // Close together where most passes are, and wider above that.
    private const double Fine = 0.25, FineTo = 8.0, Coarse = 1.0, MostFar = 40.0;
    private static double Place(double v) => v <= FineTo ? v / Fine : FineTo / Fine + (v - FineTo) / Coarse;
    private static double Value(int i) => i <= FineTo / Fine ? Math.Max(0.02, i * Fine) : FineTo + (i - FineTo / Fine) * Coarse;

    private readonly ConcurrentDictionary<int, Edge> _edges = new();
    private readonly ConcurrentDictionary<(int In, int Out), (double Low, double High)> _turns = new();

    /// <summary>The speed at the top of the air on the way out, over the entry angle, with all the lift down and all of it up. One set of flights has the edges for every exit.</summary>
    private sealed record Edge(double[] Down, double[] DownSpeed, double[] Up, double[] UpSpeed, double Load);

    /// <summary>The pass from one speed far out to another, lower one, km/s.</summary>
    public AirWay Through(double far, double leaves)
    {
        if (!(far < MostFar) || !(leaves < far))
            return default;
        double x = Place(far), y = Place(leaves), want = TopSpeed(leaves);
        int i = (int)Math.Floor(x), j = (int)Math.Floor(y);
        (x, y) = (x - i, y - j);
        EntryAngles near = Angles(i, want), next = Angles(i + 1, want), angles = new(near.Shallow + x * (next.Shallow - near.Shallow), near.Steep + x * (next.Steep - near.Steep), 0.0);
        if (!angles.Ok)
            return new AirWay(angles, 0.0, 0.0);
        var (a, b, c, d) = (Turns(i, j), Turns(i + 1, j), Turns(i, j + 1), Turns(i + 1, j + 1));
        double Mix(double p, double q, double r, double s) => (p * (1.0 - x) + q * x) * (1.0 - y) + (r * (1.0 - x) + s * x) * y;
        return new AirWay(angles, Mix(a.Low, b.Low, c.Low, d.Low), Mix(a.High, b.High, c.High, d.High));
    }

    // 0 when it stays in the air.
    private static double Exit(in Flight f) => f.Apoapsis == 0.0 ? 0.0 : f.Speed;

    private EntryAngles Angles(int far, double want)
    {
        Edge edge = _edges.GetOrAdd(far, key => FindEdge(TopSpeed(Value(key))));
        return new EntryAngles(Reaches(edge.Down, edge.DownSpeed, want), Math.Min(edge.Load, Reaches(edge.Up, edge.UpSpeed, want)), 0.0);
    }

    // The angle at which the exit falls to a speed.
    private static double Reaches(double[] angles, double[] speeds, double want)
    {
        for (int i = 1; i < angles.Length; i++)
        {
            if (speeds[i] > want)
                continue;
            return angles[i - 1] + (angles[i] - angles[i - 1]) * Math.Clamp((speeds[i - 1] - want) / Math.Max(1e-9, speeds[i - 1] - speeds[i]), 0.0, 1.0);
        }
        return angles[^1];
    }

    private Edge FindEdge(double speed)
    {
        const int Steps = 24;
        double escape = TopSpeed(0.0);
        (double[], double[]) Curve(double bank)
        {
            // From where the air is hardly felt to where the craft no longer leaves.
            double from = Lowest(g => Exit(Fly(speed, g, bank)) < speed - 0.002), to = Lowest(g => Exit(Fly(speed, g, bank)) < escape);
            double[] angles = new double[Steps + 1], speeds = new double[Steps + 1];
            for (int i = 0; i <= Steps; i++)
            {
                // Closer together at the end, where the speed falls fastest.
                double left = 1.0 - (double)i / Steps;
                angles[i] = to - (to - from) * left * left;
                speeds[i] = Math.Max(Exit(Fly(speed, angles[i], bank)), escape - 0.01);
            }
            return (angles, speeds);
        }
        (double[] down, double[] downSpeed) = Curve(180.0);
        (double[] up, double[] upSpeed) = Curve(0.0);
        return new Edge(down, downSpeed, up, upSpeed, Lowest(g => Fly(speed, g, 0.0).MostG > Craft.MaxG));
    }

    private (double Low, double High) Turns(int far, int leaves) => _turns.GetOrAdd((far, leaves), key =>
    {
        double speed = TopSpeed(Value(key.In)), want = TopSpeed(Value(key.Out));
        EntryAngles angles = Angles(key.In, want);
        double Turned(double angle)
        {
            // Between the two banks on either side, the exit speed is as good as linear after a few cuts.
            (double low, double high) = (0.0, 180.0);
            Flight a = Fly(speed, angle, low), b = Fly(speed, angle, high);
            double Of(in Flight f) => Sweep(speed, angle) + f.RangeDeg + Sweep(Math.Max(f.Speed, TopSpeed(0.02)), f.ClimbDeg) - 180.0;
            for (int i = 0; i < 12 && high - low > 0.05 && Exit(a) > want && Exit(a) - Math.Max(Exit(b), 0.0) > 0.02; i++)
            {
                double share = Exit(b) > 0.0 && i % 3 != 2 ? Math.Clamp((Exit(a) - want) / (Exit(a) - Exit(b)), 0.1, 0.9) : 0.5, middle = low + share * (high - low);
                Flight m = Fly(speed, angle, middle);
                if (Exit(m) > want)
                    (low, a) = (middle, m);
                else
                    (high, b) = (middle, m);
            }
            if (Exit(b) <= 0.0)
                return Exit(a) > 0.0 ? Of(a) : 0.0;
            double w = Math.Clamp((Exit(a) - want) / Math.Max(1e-9, Exit(a) - Exit(b)), 0.0, 1.0);
            return Of(a) * (1.0 - w) + Of(b) * w;
        }
        return (Turned(Math.Max(0.05, angles.Low)), Turned(Math.Max(0.05, angles.Ok ? angles.High : angles.Low)));
    });

    // The arc about the body between the top of the air and far out, deg.
    private double Sweep(double speed, double angleDeg)
    {
        double r = _radius + _top, h = r * speed * Math.Cos(angleDeg * Deg), p = h * h / _mu, e = Math.Sqrt(Math.Max(1.0 + 1e-9, 1.0 + (speed * speed - 2.0 * _mu / r) * p / _mu));
        return (Math.Acos(-1.0 / e) - Acos((p / r - 1.0) / e)) / Deg;
    }

    private EntryAngles Between(double speed, double apoapsis)
    {
        double x = speed / SpeedStep;
        int i = (int)Math.Floor(x), orbit = (int)Math.Round(apoapsis);
        EntryAngles a = Known(i, orbit), b = Known(i + 1, orbit);
        double w = x - i;
        return new EntryAngles(a.Shallow + w * (b.Shallow - a.Shallow), a.Steep + w * (b.Steep - a.Steep), a.GlideDeg + w * (b.GlideDeg - a.GlideDeg));
    }

    private EntryAngles Known(int speed, int orbit) => _known.GetOrAdd((speed, orbit), key => Search(key.Speed * SpeedStep, key.Orbit));

    // The lowest entry angle at which a test holds. A body with a high top of the air needs steep ones: about 35 deg at Titan.
    private static double Lowest(Func<double, bool> holds)
    {
        const double Least = 0.3, Usual = 30.0, Most = 75.0;
        return holds(Usual) ? First(Least, Usual, holds) : First(Usual, Most, holds);
    }

    // The lowest angle in a range at which a test holds, when it holds at all larger ones.
    private static double First(double from, double to, Func<double, bool> holds)
    {
        if (!holds(to))
            return to;
        for (int i = 0; i < 12; i++)
        {
            double middle = 0.5 * (from + to);
            if (holds(middle))
                to = middle;
            else
                from = middle;
        }
        return to;
    }

    /// <summary>A bank into the dip and a time to roll exist that keep the craft in, or let it out no higher than asked, and its load below the limit.</summary>
    private bool Bears(double speed, double fpaDeg, double orbit)
    {
        for (double bank = 0.0; bank <= 180.0; bank += 30.0)
            for (double sink = 0.0; sink <= 0.32; sink += 0.04)
                if (Fly(speed, fpaDeg, bank, sink) is { Hits: false } f && f.Apoapsis <= orbit && f.MostG <= Craft.MaxG)
                    return true;
        return false;
    }

    private EntryAngles Search(double speed, double orbit)
    {
        // All the lift down keeps it in, or keeps the apoapsis low enough.
        double shallow = Lowest(g => Fly(speed, g, 180.0).Apoapsis <= orbit);
        double steep = Lowest(g => Fly(speed, g, 0.0) is { } f && (f.MostG > Craft.MaxG || f.Hits));
        // All the lift up still has to come out again.
        if (orbit > 0.0)
            steep = Math.Min(steep, Lowest(g => Fly(speed, g, 0.0).Apoapsis < orbit));
        // The craft also has to stay in until it is slow enough, with a roll that takes time.
        if (steep > shallow)
            steep = First(shallow, steep, g => !Bears(speed, g, orbit));
        double glide = 0.0;
        if (steep > shallow && orbit <= 0.0)
        {
            // The least bank that keeps it in, and a little more, gives a range from the middle of what the craft can reach.
            double middle = 0.5 * (shallow + steep), bank = First(0.0, 180.0, q => Fly(speed, middle, q).Stays);
            glide = Fly(speed, middle, Math.Min(180.0, Math.Max(60.0, bank + 5.0))).RangeDeg;
        }
        return new EntryAngles(shallow, steep, glide);
    }

    /// <summary>The periapsis radius of a coast through an angle at the top of the air, km.</summary>
    public double PeOf(double speed, double fpaDeg)
    {
        double r = _radius + _top, h = r * speed * Math.Cos(fpaDeg * Deg), energy = speed * speed / 2.0 - _mu / r;
        double e = Math.Sqrt(Math.Max(0.0, 1.0 + 2.0 * energy * h * h / (_mu * _mu)));
        return h * h / _mu / (1.0 + e);
    }

    /// <summary>The angle at the top of the air of a coast to a periapsis radius, km: the other way round from <see cref="PeOf"/>.</summary>
    public double AngleOf(double speed, double pe)
    {
        double r = _radius + _top;
        return Acos(pe * Math.Sqrt(speed * speed + 2.0 * _mu * (1.0 / pe - 1.0 / r)) / (r * speed)) / Deg;
    }

    /// <summary>The error of the periapsis that an entry can bear, km: a quarter of the window of the craft, less close to an edge of it, or 3 km without one.</summary>
    internal static double PeError(PlanBody b, EntryCraft? ship, double vinf, double pe, double apoapsis = 0.0, double leaves = 0.0)
    {
        if (b.Air == null || ship is not { } craft)
            return 3.0;
        EntryWindow w = b.Air.For(craft);
        double speed = Math.Sqrt(vinf * vinf + PlanCosts.EscapeSq(b, b.Radius + b.EntryAlt));
        EntryAngles a = leaves > 0.0 ? w.Through(vinf, leaves).Angles : w.Between(speed, apoapsis);
        if (!a.Ok)
            return 1.0;
        double high = w.PeOf(speed, a.Shallow), low = w.PeOf(speed, a.Steep);
        return Math.Max(0.5, Math.Min(0.25 * (high - low), 0.7 * Math.Min(high - pe, pe - low)));
    }
}

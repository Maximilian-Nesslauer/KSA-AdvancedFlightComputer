using System;
using System.Collections.Concurrent;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>The craft in the air of a body, as the entry needs it.</summary>
/// <param name="Ballistic">Mass over drag area, kg/m^2.</param>
/// <param name="LiftToDrag">Lift over drag in the entry attitude.</param>
/// <param name="MaxG">The most load to plan with, in g.</param>
public readonly record struct EntryCraft(double Ballistic, double LiftToDrag, double MaxG);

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

    public EntryWindow For(EntryCraft craft) => _windows.GetOrAdd(craft, c => new EntryWindow(this, c));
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
        public bool Stays => Apoapsis == 0.0 && !Hits;
    }

    private double Density(double h) => _air.Density(h);

    /// <summary>Flies from the top of the air. Speeds in km/s, angles in deg, the entry angle positive down.</summary>
    public Flight Fly(double speed, double fpaDeg, double bankDeg) => Fly(speed, fpaDeg, bankDeg, double.NegativeInfinity);

    /// <summary>The same down to orbital speed, with a roll that starts when the sink rate falls to <paramref name="sink"/>, km/s, and then holds the height.</summary>
    private Flight Fly(double speed, double fpaDeg, double bankDeg, double sink)
    {
        bool rolls = false;
        double r = _radius + _top, v = speed, g = -fpaDeg * Deg, range = 0.0, most = 0.0;
        double lift = Craft.LiftToDrag * Math.Cos(bankDeg * Deg), side = Math.Sqrt(1.0 + Craft.LiftToDrag * Craft.LiftToDrag), slow = 0.25 * Math.Sqrt(_mu / _radius);
        (double R, double V, double G, double S) Rate(double r0, double v0, double g0)
        {
            double drag = 0.5 * Density(r0 - _radius) * v0 * v0 * 1e3 / Craft.Ballistic, pull = _mu / (r0 * r0), sin = Math.Sin(g0), cos = Math.Cos(g0);
            return (v0 * sin, -drag - pull * sin, (lift * drag + (v0 * v0 / r0 - pull) * cos) / v0, v0 * cos / r0);
        }
        for (int i = 0; i < 12000; i++)
        {
            double drag = 0.5 * Density(r - _radius) * v * v * 1e3 / Craft.Ballistic;
            rolls |= v * Math.Sin(g) > -sink && drag > 1e-3 * G0;
            most = Math.Max(most, drag * side / G0);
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
                    return new Flight(double.PositiveInfinity, most, range / Deg, v);
                double semi = -_mu / (2.0 * energy);
                return new Flight(semi * (1.0 + Math.Sqrt(Math.Max(0.0, 1.0 - h * h / (_mu * semi)))), most, range / Deg, v);
            }
            if (v < slow)
                break;
            if (r < _radius + 0.02 * _top)
                return new Flight(0.0, most, range / Deg, v, Hits: true);
        }
        return new Flight(0.0, most, range / Deg, v);
    }

    /// <summary>The angles for a landing at a speed at the top of the air, km/s.</summary>
    public EntryAngles At(double speed) => Between(speed, 0.0);

    /// <summary>The angles from which the lift can leave the air with an apoapsis at this radius, km.</summary>
    public EntryAngles ForOrbit(double speed, double apoapsis) => Between(speed, apoapsis);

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

    /// <summary>A bank into the dip and a time to roll exist that keep the craft in and its load below the limit.</summary>
    private bool Bears(double speed, double fpaDeg)
    {
        for (double bank = 0.0; bank <= 180.0; bank += 30.0)
            for (double sink = 0.0; sink <= 0.32; sink += 0.04)
                if (Fly(speed, fpaDeg, bank, sink) is { Stays: true } f && f.MostG <= Craft.MaxG)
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
            steep = First(shallow, steep, g => !Bears(speed, g));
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

    /// <summary>The error of the periapsis that an entry can bear, km: a quarter of the window of the craft, less close to an edge of it, or 3 km without one.</summary>
    internal static double PeError(PlanBody b, EntryCraft? ship, double vinf, double pe, double apoapsis = 0.0)
    {
        if (b.Air == null || ship is not { } craft)
            return 3.0;
        EntryWindow w = b.Air.For(craft);
        double speed = Math.Sqrt(vinf * vinf + PlanCosts.EscapeSq(b, b.Radius + b.EntryAlt));
        EntryAngles a = w.Between(speed, apoapsis);
        if (!a.Ok)
            return 1.0;
        double high = w.PeOf(speed, a.Shallow), low = w.PeOf(speed, a.Steep);
        return Math.Max(0.5, Math.Min(0.25 * (high - low), 0.7 * Math.Min(high - pe, pe - low)));
    }
}

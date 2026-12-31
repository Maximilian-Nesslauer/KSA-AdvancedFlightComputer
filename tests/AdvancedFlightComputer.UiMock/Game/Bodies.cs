using AdvancedFlightComputer.Planner.Engine;
using AdvancedFlightComputer.Planner.Tests;
using Brutal.Numerics;

// Stand-ins for the bodies and orbits of KSA, with the members that the linked sources read. SI units and seconds as in the game. The state behind them is the one of the planner engine.
namespace KSA;

public readonly record struct UniverseTime(double Value) : IComparable<UniverseTime>
{
    public double Seconds() => Value;
    internal double Days => Value / PlanMath.DayS;

    public int CompareTo(UniverseTime other) => Value.CompareTo(other.Value);
    public static UniverseTime operator +(UniverseTime a, UniverseTime b) => new(a.Value + b.Value);
    public static UniverseTime operator -(UniverseTime a, UniverseTime b) => new(a.Value - b.Value);
    public static bool operator <(UniverseTime a, UniverseTime b) => a.Value < b.Value;
    public static bool operator >(UniverseTime a, UniverseTime b) => a.Value > b.Value;
    public static bool operator <=(UniverseTime a, UniverseTime b) => a.Value <= b.Value;
    public static bool operator >=(UniverseTime a, UniverseTime b) => a.Value >= b.Value;
}

public class Astronomical
{
    public string Id = "";

    public virtual double3 GetPositionEcl() => default;
}

public interface IFollowable
{
    double MeanRadius { get; }
    double3 GetPositionEcl();
}

public interface IOrbiter
{
    string Id { get; }
    IParentBody Parent { get; }
    Orbit Orbit { get; }
}

public interface IParentBody
{
    string Id { get; }
    double Mu { get; }
    double MeanRadius { get; }
    double SphereOfInfluence { get; }
    double GetNearSurfaceRadius();
    double GetAngularVelocity();
    doubleQuat GetCci2Cce();
    doubleQuat GetCci2Ccf();
    doubleQuat GetCcf2Cci(UniverseTime at);
    double3 GetLlaFromCcf(double3 at);
    PhysicalAtmosphere? GetPhysicalAtmosphere();
}

public sealed class PhysicalAtmosphere(EntryAir air, double height)
{
    /// <summary>m.</summary>
    public double Height => height;

    public (double Density, double Altitude) ComputeConditionsAtAltitude(double altitude) => (air.Density(altitude / 1000.0), altitude);
}

public struct StateVectors
{
    public double3 PositionCci, VelocityCci;

    /// <summary>From velocity, normal and outward to the frame of the parent. The game may order the axes in another way: what is made with this frame is only read with it.</summary>
    public readonly doubleQuat? GetVlf2ParentCci()
    {
        double3 along = double3.Normalize(VelocityCci), normal = double3.Normalize(double3.Cross(PositionCci, VelocityCci));
        return doubleQuat.FromAxes(along, normal, double3.Cross(along, normal));
    }
}

/// <summary>An orbit in the CCI frame of its parent: the ellipse of a body, or the coast of a craft from a state.</summary>
public sealed class Orbit
{
    private readonly PlanEllipse? _ellipse;
    private readonly V3 _r, _v;
    private readonly double _t, _mu;

    public IParentBody Parent { get; }
    public double Eccentricity { get; }
    public double Periapsis { get; }
    public double Apoapsis { get; }
    public double Period { get; }

    internal Orbit(IParentBody parent, PlanEllipse ellipse)
    {
        (Parent, _mu) = (parent, parent.Mu / 1e9);
        // The speeds follow from the gravity of the parent, as in the game.
        _ellipse = ellipse with { SpeedMu = _mu };
        Eccentricity = ellipse.Eccentricity;
        Periapsis = 1000.0 * ellipse.SemiMajor * (1.0 - Eccentricity);
        Apoapsis = 1000.0 * ellipse.SemiMajor * (1.0 + Eccentricity);
        Period = 2.0 * Math.PI / ellipse.Rate * PlanMath.DayS;
    }

    /// <param name="r">In the common frame of the planner, km.</param>
    internal Orbit(IParentBody parent, V3 r, V3 v, double days)
    {
        (Parent, _mu, _r, _v, _t) = (parent, parent.Mu / 1e9, r, v, days);
        (double pe, double e, _) = PlanNext.Shape(r, v, _mu);
        Eccentricity = e;
        Periapsis = 1000.0 * pe;
        Apoapsis = e < 1.0 ? 1000.0 * pe * (1.0 + e) / (1.0 - e) : double.PositiveInfinity;
        Period = e < 1.0 ? 2.0 * Math.PI * Math.Sqrt(Math.Pow(pe / (1.0 - e), 3.0) / _mu) : double.PositiveInfinity;
    }

    public bool IsBound() => Eccentricity < 1.0;

    /// <summary>In the common frame, km and km/s.</summary>
    internal (V3 R, V3 V) At(double days) => _ellipse?.At(days) ?? PlanMath.Coast(_r, _v, days - _t, _mu);

    public StateVectors GetStateVectorsAt(UniverseTime at)
    {
        (V3 r, V3 v) = At(at.Days);
        doubleQuat toParent = Parent.GetCci2Cce().Inverse();
        return new StateVectors { PositionCci = r.Game().Transform(toParent) * 1000.0, VelocityCci = v.Game().Transform(toParent) * 1000.0 };
    }

    public StateVectors StateVectors => GetStateVectorsAt(Universe.GetElapsedTime());

    /// <summary>The place that Burn.Create takes. Only passed on.</summary>
    public UniverseTime GetPointAt(UniverseTime at) => at;
}

/// <summary>The star.</summary>
public class FixedStar : Astronomical, IParentBody, IFollowable
{
    public double Mu { get; init; }
    public double MeanRadius { get; init; } = 6.957e8;
    public double SphereOfInfluence => double.PositiveInfinity;
    string IParentBody.Id => Id;

    public double GetNearSurfaceRadius() => MeanRadius;
    public double GetAngularVelocity() => 0.0;
    public doubleQuat GetCci2Cce() => doubleQuat.Identity;
    public doubleQuat GetCci2Ccf() => doubleQuat.Identity;
    public doubleQuat GetCcf2Cci(UniverseTime at) => doubleQuat.Identity;
    public double3 GetLlaFromCcf(double3 at) => default;
    public PhysicalAtmosphere? GetPhysicalAtmosphere() => null;
}

/// <summary>A planet or a moon, from a body of the planner tests.</summary>
public class Celestial : Astronomical, IParentBody, IOrbiter, IFollowable
{
    private readonly PlanBody _body;

    internal Celestial(PlanBody body, IParentBody parent)
    {
        (_body, Parent, Id) = (body, parent, body.Name);
        Orbit = new Orbit(parent, body.Orbit);
        SphereOfInfluence = 1000.0 * body.Orbit.SemiMajor * Math.Pow(Mu / parent.Mu, 0.4);
    }

    public IParentBody Parent { get; }
    public Orbit Orbit { get; }
    public double Mu => _body.Mu * 1e9;
    public double MeanRadius => _body.Radius * 1000.0;
    public double SphereOfInfluence { get; }
    string IParentBody.Id => Id;
    string IOrbiter.Id => Id;

    public virtual double GetNearSurfaceRadius() => MeanRadius + 1000.0 * _body.LowAlt / 1.2;
    public virtual PhysicalAtmosphere? GetPhysicalAtmosphere() => null;
    public double GetAngularVelocity() => (_body.FacesParent ? _body.Orbit.Rate : _body.SpinRate * PlanMath.Deg) / PlanMath.DayS;
    public doubleQuat GetCci2Cce() => doubleQuat.FromAxes(_body.AxisX.Game(), _body.AxisY.Game(), _body.AxisZ.Game());
    public doubleQuat GetCci2Ccf() => GetCcf2Cci(Universe.GetElapsedTime()).Inverse();

    public doubleQuat GetCcf2Cci(UniverseTime at)
    {
        double half = 0.5 * _body.Spin(at.Days) * PlanMath.Deg;
        return new doubleQuat(0.0, 0.0, Math.Sin(half), Math.Cos(half));
    }

    /// <summary>Latitude and longitude, deg, and the altitude, m.</summary>
    public double3 GetLlaFromCcf(double3 at) => new(Math.Asin(at.Z / at.Length()) / PlanMath.Deg, Math.Atan2(at.Y, at.X) / PlanMath.Deg, at.Length() - MeanRadius);

    public override double3 GetPositionEcl()
    {
        double3 above = Parent is Astronomical parent ? parent.GetPositionEcl() : default;
        return above + Orbit.At(Universe.GetElapsedTime().Days).R.Game() * 1000.0;
    }
}

public sealed class AtmosphericBody : Celestial
{
    private readonly double _top;
    private readonly PhysicalAtmosphere? _air;

    internal AtmosphericBody(PlanBody body, IParentBody parent) : base(body, parent)
    {
        _top = 1000.0 * body.EntryAlt;
        _air = GameAir.Of(body) is { } air ? new PhysicalAtmosphere(air, _top) : null;
    }

    public override double GetNearSurfaceRadius() => MeanRadius + _top;
    public override PhysicalAtmosphere? GetPhysicalAtmosphere() => _air;
}

public sealed class CelestialSystem
{
    private readonly List<Astronomical> _all = new();
    private readonly FixedStar _star;

    internal CelestialSystem(PlanSystem system, string home)
    {
        _star = new FixedStar { Id = system.Star, Mu = system.Mu * 1e9 };
        _all.Add(_star);
        var made = new Dictionary<string, Celestial>();
        // The stations of the tests stay out: the craft are those of the scenario.
        foreach (PlanBody body in system.All.Where(b => !b.Craft))
        {
            IParentBody parent = body.Parent is { } around ? made[around.Name] : _star;
            Celestial celestial = body.EntryAlt > 0.0 ? new AtmosphericBody(body, parent) : new Celestial(body, parent);
            made[body.Name] = celestial;
            _all.Add(celestial);
        }
        HomeBody = made[home];
    }

    public Astronomical[] All => _all.ToArray();
    public IParentBody? HomeBody { get; }
    public IParentBody? GetWorldSun() => _star;
    public Astronomical? Get(string id) => _all.Find(a => a.Id == id);
    internal Celestial Body(string id) => (Celestial)Get(id)!;
    internal void Add(Vehicle craft) => _all.Add(craft);
}

internal static class PlannerVectors
{
    public static double3 Game(this V3 v) => new(v.X, v.Y, v.Z);
    public static V3 Planner(this double3 v) => new(v.X, v.Y, v.Z);
}

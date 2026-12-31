using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>What a line or a mark of a picture stands for. The picture picks the colour.</summary>
public enum SceneInk { Body, Path, PathNow, Orbit, Burn, Site, Target, Track, Sun }

/// <param name="Event">The event a click opens, or -1.</param>
/// <param name="Body">The body a click adds, or empty.</param>
/// <param name="Leg">The leg a click opens, or -1.</param>
/// <param name="Burn">The burn as the craft makes it, in the frame of the picture, or null for one of the plan alone.</param>
/// <param name="Ground">For a place on the ground: the longitude of the prime meridian that it is given for, deg. It turns with the ground, and all else stays with the stars, where the orbits of the game are.</param>
public sealed record SceneMark(V3 At, string Label, SceneInk Ink, int Event = -1, string Body = "", int Leg = -1, CraftBurn? Burn = null, double? Ground = null);

/// <param name="Leg">The leg the line is a part of, or -1. It sets the colour.</param>
/// <param name="Ground">As at <see cref="SceneMark"/>.</param>
public sealed record SceneLine(V3[] Points, SceneInk Ink, bool Dashed = false, int Leg = -1, double? Ground = null);

/// <summary>Lines and marks in km, about a body at the origin. It is a map of coasts while <see cref="Radius"/> is 0, and else a globe.</summary>
public sealed class PlanScene
{
    public List<SceneLine> Lines { get; } = new();
    public List<SceneMark> Marks { get; } = new();
    /// <summary>The hyperbolas of the event, the one it arrives on first.</summary>
    public List<PlanPass> Passes { get; } = new();
    public double Radius { get; init; }
    /// <summary>The burn that leaves the event, in the frame of the picture, when it is one on an orbit that is known. Never one before the departure.</summary>
    public CraftBurn? Burn { get; private set; }
    /// <summary>What the picture has to show, as a distance from the origin.</summary>
    public double Extent { get; set; } = 1.0;
    /// <summary>The direction to the star from a globe, and the longitude of its prime meridian, deg.</summary>
    public V3 Sun { get; init; } = new(1.0, 0.0, 0.0);
    public double Spin { get; init; }
    /// <summary>A good place to look from.</summary>
    public V3 Eye { get; set; } = PlanCosts.Direction(-90.0, 58.0);

    private const int Steps = 96;
    /// <summary>The legs that end and begin at the event.</summary>
    private int _into = -1, _away = -1;

    #region Map

    /// <summary>The coasts about the star, or about one planet when <paramref name="centre"/> names it.</summary>
    /// <param name="leg">The leg to stand out, or -1 for all alike.</param>
    public static PlanScene Map(PlanSystem system, MissionPlan plan, PlanSolution? solution, PlanBody? centre, int leg, LaunchPlan? launch = null, CraftBurn? burn = null)
    {
        var scene = new PlanScene();
        bool solved = solution is { Ok: true } && solution.Plan.Events.Count == plan.Events.Count;
        double time = solved ? solution!.Stops[0].T : plan.Earliest;
        var used = new HashSet<PlanBody>();
        foreach (PlanEvent e in plan.Events)
        {
            PlanBody body = system[e.Body];
            used.Add(body);
            if (body.Parent is { } parent)
                used.Add(parent);
        }
        double far = used.Where(b => b.Parent == centre).Select(b => b.Orbit.SemiMajor * (1.0 + b.Orbit.Eccentricity)).DefaultIfEmpty(0.0).Max();
        // About a planet without an event at its moons yet, the map goes as far as the largest of them, because that is where a click adds one.
        if (!(far > 0.0))
            far = centre == null ? 1.7 * Au / 1.3 : system.All.Where(b => b.Parent == centre && b is { Craft: false, Small: false }).OrderByDescending(b => b.Mu).Take(3).Select(b => 1.3 * b.Orbit.SemiMajor).DefaultIfEmpty(centre.Radius * 5.0).Max();
        foreach (PlanBody body in system.All)
        {
            // The rest of the system only gives a sense of place, so the small ones stay out.
            bool own = used.Contains(body);
            if (body.Parent != centre || (!own && (body.Craft || body.Small || body.Orbit.SemiMajor > 1.3 * far)))
                continue;
            scene.Lines.Add(new SceneLine(Ring(body.Orbit), body.Craft ? SceneInk.Target : SceneInk.Body));
            scene.Marks.Add(new SceneMark(body.Orbit.At(time).R, own ? "" : body.Name, body.Craft ? SceneInk.Target : SceneInk.Body, Body: body.Name));
        }
        if (solved)
        {
            for (int i = 0; i < solution!.Legs.Count; i++)
            {
                if (solution.Legs[i].Centre != centre)
                    continue;
                // From the orbit of the craft to a moon: the coast that the burn really starts.
                bool real = centre != null && burn is { Phasing: false } made && made.Stop == i && made.Centre == centre.Name;
                V3[] path = real ? CraftBurn.Outward(burn!.Out.R, burn.Out.V, centre!.Mu, solution.Legs[i].To.Length, Steps * 2) : solution.Legs[i].Whole(Steps * 4);
                scene.Lines.Add(new SceneLine(path, leg < 0 || i == leg ? SceneInk.PathNow : SceneInk.Path, Leg: i));
                if (solution.Legs[i].Trim is { } trim)
                    scene.Marks.Add(new SceneMark(trim.Position, "CORRECTION LEG " + (i + 1), SceneInk.Burn, Leg: i));
                if (solution.Legs[i].Burn is { } dsm)
                    scene.Marks.Add(new SceneMark(dsm.Position, "BURN LEG " + (i + 1), SceneInk.Burn, Leg: i));
                // The way from a capture out to its apoapsis can be many times as wide as the moons, so it fills the picture only on its own page.
                far = Math.Max(far, (i == leg ? path : solution.Legs[i].Path(Steps)).Max(p => p.Length));
            }
            if (centre != null)
                scene.Passing(system, solution, centre, leg, launch, burn);
            for (int i = 0; i < plan.Events.Count; i++)
            {
                PlanBody body = system[plan.Events[i].Body];
                PlanBody? at = body.Parent == centre ? body : body.Parent is { } parent && parent.Parent == centre ? parent : null;
                if (body == centre || at == null)
                    continue;
                // One mark for a planet and its moons.
                if (at != body && i > 0 && (system[plan.Events[i - 1].Body] is var b && (b == at || b.Parent == at)))
                    continue;
                scene.Marks.Add(new SceneMark(at.Orbit.At(solution.Stops[i].T).R, "E" + (i + 1) + " " + at.Name, SceneInk.Burn, i));
            }
        }
        scene.Extent = 1.08 * far;
        return scene;
    }

    // The ways in to the body of the map and out of it, out to its sphere of influence, with the orbit between them.
    private void Passing(PlanSystem system, PlanSolution s, PlanBody b, int leg, LaunchPlan? launch, CraftBurn? burn)
    {
        if (burn != null && burn.Centre == b.Name)
            Orbit(b, burn, v => v, burn.Stop < s.Legs.Count && Goes(b, burn, s.Legs[burn.Stop]));
        for (int i = 0; i < s.Stops.Count; i++)
        {
            PlanEvent e = s.Plan.Events[i];
            PlanStop at = s.Stops[i];
            if (system[e.Body] != b || at.Direct)
                continue;
            PlanLeg? into = i > 0 && s.Legs[i - 1].Centre != b ? s.Legs[i - 1] : null, away = i < s.Legs.Count && s.Legs[i].Centre != b ? s.Legs[i] : null;
            V3? comes = into?.Arriving, goes = away?.Leaving;
            if (goes is { } on && Leaves(b, e, at, away!, i, burn) is { } real)
            {
                Lines.Add(new SceneLine(CraftBurn.Outward(real.Out.R, real.Out.V, b.Mu, b.Sphere > real.R.Length ? b.Sphere : 60.0 * b.Radius, Steps), leg < 0 || leg == i ? SceneInk.PathNow : SceneInk.Path, Leg: i));
                goes = null;
            }
            V3 normal = i == 0 && goes is { } out_ ? b.FromBody(Leaving(b, e, b.ToBody(out_), launch))
                : at.Orbit is { HasPlane: true } held ? held.Normal : at.PassNormal != V3.Zero ? b.FromBody(at.PassNormal)
                : comes is { } x && goes is { } y && e.Then == Outcome.PassOn && V3.Cross(x, y).Length > 1e-9 * x.Length * y.Length ? V3.Cross(x, y).Unit()
                : (comes ?? goes) is { } v ? b.FromBody(PlanLimits.Plane(b.ToBody(v), e).Normal) : V3.Zero;
            if (normal == V3.Zero)
                continue;
            double rp = at.PeRadius > 0.0 ? at.PeRadius : b.Radius + (comes is { } fast && e.Then == Outcome.Orbit ? at.Orbit is { } o && !e.Dips ? o.Pe : PlanCosts.ArrivalPe(b, e, fast.Length) : e.Then == Outcome.PassOn ? e.MinAlt : e.Pe);
            (_into, _away) = (i - 1, i);
            foreach ((V3? way, bool inbound) in new[] { (comes, true), (goes, false) })
            {
                if (way is not { } far || !(far.Length > 0.0))
                    continue;
                // A leg of its own page is bright, and the rest of the plan stays in its colour.
                V3 toPe = Side(b, inbound ? far : (far - normal * V3.Dot(far, normal)).Unit() * far.Length, normal, rp, inbound, leg < 0 || leg == (inbound ? i - 1 : i) ? SceneInk.PathNow : SceneInk.Path);
                if (inbound && e.Then == Outcome.Orbit && at.Orbit is { } ring && !(i < s.Legs.Count && s.Legs[i].Lead.Count > 0))
                    Ellipse(b, toPe, normal, ring.Pe, Math.Max(ring.Pe, ring.Ap), SceneInk.Orbit);
            }
        }
        Passes.Clear();
    }

    /// <summary>This burn is the departure itself: to a moon, or out of the sphere of the body.</summary>
    private static bool Goes(PlanBody b, CraftBurn burn, PlanLeg away) => !burn.Phasing && (away.Leaving == null || burn.Escapes(b));

    /// <summary>The burn that leaves a stop: the real one of the craft, or the one the plan prices on the orbit it knows. Null for a flight to a moon and from an orbit in any plane, unless the real one is known.</summary>
    private static CraftBurn? Leaves(PlanBody b, PlanEvent e, PlanStop at, PlanLeg away, int index, CraftBurn? burn)
    {
        if (burn != null && burn.Stop == index && burn.Centre == b.Name && Goes(b, burn, away))
            return burn;
        if (away.Leaving is not { } leaving || e.FromSite || at.Direct || e.Then is not (Outcome.Start or Outcome.Orbit))
            return null;
        return (index == 0 ? e.Parked : at.Orbit) is { HasPlane: true } held ? PlanLeave.Place(b, held, leaving, at.DepartAt ?? at.T, index) : null;
    }

    // The orbit the craft burns from, and the one that a burn before the departure leaves it on.
    private void Orbit(PlanBody b, CraftBurn burn, Func<V3, V3> frame, bool goes)
    {
        burn = burn.In(frame);
        void Ring(V3 r, V3 v, SceneInk ink)
        {
            (V3 toPe, V3 normal, double pe, double e) = CraftBurn.Shape(r, v, b.Mu);
            if (e < 1.0)
                Ellipse(b, toPe, normal, pe - b.Radius, pe * (1.0 + e) / (1.0 - e) - b.Radius, ink);
        }
        Ring(burn.R, burn.V, SceneInk.Orbit);
        if (!goes)
            Ring(burn.Out.R, burn.Out.V, SceneInk.PathNow);
        Marks.Add(new SceneMark(burn.R, goes ? "DEPARTURE BURN" : "PHASING BURN", SceneInk.Burn, Burn: burn));
    }

    // Half of a hyperbola, from its periapsis to the edge of the sphere of influence.
    private V3 Side(PlanBody b, V3 v, V3 normal, double rp, bool inbound, SceneInk ink)
    {
        double e = 1.0 + rp * V3.Dot(v, v) / b.Mu, p = rp * (1.0 + e), ni = Math.Acos(-1.0 / e), edge = b.Sphere > rp ? b.Sphere : 60.0 * b.Radius, end = Math.Min(ni * 0.99999, Acos((p / edge - 1.0) / e));
        V3 far = inbound ? -v.Unit() : v.Unit(), side = V3.Cross(normal, far), toPe = far * Math.Cos(ni) + side * (inbound ? Math.Sin(ni) : -Math.Sin(ni)), along = V3.Cross(normal, toPe);
        var points = new V3[2 * Steps + 1];
        for (int i = 0; i <= 2 * Steps; i++)
        {
            // Even steps of the angle near the body, and of the distance far out.
            double nu = i <= Steps ? 0.8 * end * i / Steps : Acos((p / (p / (1.0 + e * Math.Cos(0.8 * end)) * Math.Pow(edge / (p / (1.0 + e * Math.Cos(0.8 * end))), (i - Steps) / (double)Steps)) - 1.0) / e);
            points[inbound ? 2 * Steps - i : i] = Conic(toPe, along, e, p, inbound ? -nu : nu);
        }
        Lines.Add(new SceneLine(points, ink, Leg: inbound ? _into : _away));
        return toPe;
    }

    private static V3[] Ring(PlanEllipse orbit)
    {
        var points = new V3[Steps * 2 + 1];
        for (int i = 0; i < points.Length; i++)
            points[i] = Conic(orbit.ToPeriapsis, orbit.Along, orbit.Eccentricity, orbit.SemiMajor * (1.0 - orbit.Eccentricity * orbit.Eccentricity), 2.0 * Math.PI * i / (points.Length - 1));
        return points;
    }

    #endregion

    #region Globe

    /// <summary>One event seen from its body, in the body frame.</summary>
    public static PlanScene Event(PlanSystem system, PlanSolution solution, int index, LaunchPlan? launch, CraftBurn? burn = null)
    {
        MissionPlan plan = solution.Plan;
        PlanEvent e = plan.Events[index];
        PlanBody b = system[e.Body];
        // A craft has no globe to stand at.
        if (b.Craft)
            return Map(system, plan, solution, b.Parent, Math.Max(0, index - 1), launch, burn);
        PlanStop at = solution.Stops[index];
        PlanLeg? into = index > 0 ? solution.Legs[index - 1] : null, away = index < plan.Last ? solution.Legs[index] : null;
        CraftBurn? own = away != null && burn != null && burn.Stop == index && burn.Centre == b.Name ? burn : null;
        double time = index == 0 && own != null && Goes(b, own, away!) ? own.T : at.Land?.Orbit?.PassAt ?? at.T;
        V3 sun = at.Land?.Sun ?? b.ToBody(-b.FromStar(time)).Unit();
        // The arrival of a landing moves so that the site is under it, so the globe turns with the site.
        double spin = at.Land is { Site: { } p, Orbit: null } ? Longitude(p.P) - e.Lon : b.Spin(time);
        var scene = new PlanScene { Radius = b.Radius, Sun = sun, Spin = spin, _into = index - 1, _away = index < plan.Last ? index : -1 };
        V3? arriving = into?.Arriving is { } vi && vi.Length > 0.0 ? b.ToBody(vi) : null, leaving = away?.Leaving is { } vo && vo.Length > 0.0 ? b.ToBody(vo) : null;

        if (at.Land is { } land)
            scene.Landing(b, e, land);
        else if (at.Meet is { } meet)
            scene.Meeting(system, b, e, at, meet, into);
        else if (e.Then == Outcome.PassOn)
            scene.Flyby(b, e, at, arriving, leaving);
        else
        {
            if (index == 0)
                scene.Departure(b, e, at, away!, leaving, launch, own);
            else if (at.Direct && into?.Centre == b)
            {
                scene.Lines.Add(new SceneLine(into.Path(Steps * 2).Select(b.ToBody).ToArray(), SceneInk.PathNow, Leg: index - 1));
                scene.Extent = 1.2 * into.To.Length;
                scene.Eye = Side(b.ToBody(into.Normal));
            }
            else if (at.Direct)
            {
                V3 normal = b.ToBody(V3.Cross(away!.From, away.Velocity)).Unit();
                scene.Lines.Add(new SceneLine(away.Path(Steps * 2).Select(b.ToBody).ToArray(), SceneInk.PathNow, Leg: index));
                scene.Extent = 1.2 * away.To.Length;
                scene.Eye = Side(normal);
            }
            else if (arriving is { } to && at.Orbit is { } picked)
            {
                V3 n = b.ToBody(picked.Normal);
                double pe = e.Dips ? PlanCosts.ArrivalPe(b, at.Flown(e), to.Length) : picked.Pe;
                scene.Captured(b, e.Dips ? at.Flown(e) : e with { Ap = picked.Ap }, scene.Hyperbola(b, to, n, b.Radius + pe, inbound: true, SceneInk.PathNow, whole: true), n, pe);
            }
            else if (arriving is { } v)
            {
                double pe = PlanCosts.ArrivalPe(b, e, v.Length);
                V3 n = PlanLimits.Plane(v, e).Normal;
                V3 toPe = scene.Hyperbola(b, v, n, b.Radius + pe, inbound: true, SceneInk.PathNow, whole: true);
                scene.Captured(b, e, toPe, n, pe);
            }
            else if (at.Orbit is { } held)
            {
                scene.Captured(b, e, b.ToBody(held.ToPeriapsis), b.ToBody(held.Normal), e.Dips ? e.Dip : e.Pe);
                if (into != null)
                    scene.FromMoon(b, into);
            }
            if (index > 0 && away != null && Leaves(b, e, at, away, index, own) is { } real)
                scene.Real(b, real, away);
            else if (index > 0 && leaving is { } next && !(at.Direct && into?.Centre == b))
                scene.Hyperbola(b, next, at.Orbit is { HasPlane: true } from ? b.ToBody(from.Normal) : PlanLimits.Plane(next, e).Normal, b.Radius + e.Pe, inbound: false, SceneInk.Path, dashed: true);
            // A burn before the departure comes on top of the planned way out.
            if (own != null && !Goes(b, own, away!))
                scene.Orbit(b, own, b.ToBody, goes: false);
            if (own != null)
                scene.Extent = Math.Max(scene.Extent, 1.3 * own.R.Length);
        }
        return scene;
    }

    /// <summary>The plane of the way out of the first body: that of the launch, or the one nearest to the orbit the craft is in. Two planes of one inclination hold a way out, so the inclination does not tell which.</summary>
    private static V3 Leaving(PlanBody b, PlanEvent e, V3 v, LaunchPlan? launch)
    {
        if (e.FromSite && launch?.Best is { } lift)
            return lift.Normal;
        V3 way = v.Unit();
        if (e.Parked is { HasPlane: true } parked && b.ToBody(parked.Normal) is var own && (own - way * V3.Dot(own, way)) is var flat && flat.Length > 1e-6)
            return flat.Unit();
        return PlanLimits.Plane(v, PlanEdit.FromLatitude(e, v)).Normal;
    }

    // The orbit before a burn, and the coast after it from where the craft is then.
    private void Real(PlanBody b, CraftBurn burn, PlanLeg away)
    {
        Orbit(b, burn, b.ToBody, goes: true);
        CraftBurn own = burn.In(b.ToBody);
        Burn = own;
        PlanPass? way = own.Way(b.Mu);
        double to = way != null || away.Leaving != null ? 12.0 * Math.Max(own.R.Length, b.Radius) : Math.Max(away.To.Length, own.R.Length);
        Lines.Add(new SceneLine(CraftBurn.Outward(own.Out.R, own.Out.V, b.Mu, to, Steps), SceneInk.PathNow, Leg: _away));
        if (way != null)
            Passes.Add(way);
    }

    private void Departure(PlanBody b, PlanEvent e, PlanStop at, PlanLeg away, V3? leaving, LaunchPlan? launch, CraftBurn? burn)
    {
        if (Leaves(b, e, at, away, 0, burn) is { } real)
        {
            Real(b, real, away);
            Extent = 3.2 * real.R.Length;
            Eye = Side(b.ToBody(V3.Cross(real.R, real.V)).Unit());
            return;
        }
        double rp = b.Radius + e.Pe;
        Extent = 3.2 * rp;
        LiftOffOption? lift = e.FromSite ? launch?.Best : null;
        HeldOrbit? parked = e.Parked is { HasPlane: true } own ? own : null;
        V3 normal;
        if (leaving is { } v)
        {
            normal = Leaving(b, e, v, launch);
            V3 toPe = Hyperbola(b, v, normal, rp, inbound: false, SceneInk.PathNow);
            Marks.Add(new SceneMark(toPe * rp, "DEPARTURE BURN", SceneInk.Burn));
        }
        else
        {
            V3 from = b.ToBody(away.From);
            normal = lift?.Normal ?? b.ToBody(V3.Cross(away.From, away.Velocity)).Unit();
            Near(b, away, _away);
            Marks.Add(new SceneMark(from, "DEPARTURE BURN", SceneInk.Burn));
        }
        if (parked is { } held)
            Ellipse(b, b.ToBody(held.ToPeriapsis), b.ToBody(held.Normal), held.Pe, held.Ap, SceneInk.Orbit);
        else
            Circle(normal, rp, SceneInk.Orbit);
        Eye = Side(normal);
        if (lift != null)
        {
            // Where the site is at the lift-off, and not at the burn.
            Marks.Add(new SceneMark(lift.Site * b.Radius, e.Site.Length > 0 ? e.Site : "SITE", SceneInk.Site, Ground: Longitude(lift.Site) - e.Lon));
            Eye = (lift.Site + Side(normal) * 0.8).Unit();
        }
    }

    private void Flyby(PlanBody b, PlanEvent e, PlanStop at, V3? arriving, V3? leaving)
    {
        double rp = at.PeRadius > 0.0 ? at.PeRadius : b.Radius + e.MinAlt;
        Extent = Math.Max(3.0 * b.Radius, 2.6 * rp);
        if (arriving is not { } a)
            return;
        V3 normal = at.PassNormal != V3.Zero ? at.PassNormal : leaving is { } c && V3.Cross(a, c).Length > 1e-9 * a.Length * c.Length ? V3.Cross(a, c).Unit() : PlanLimits.Lowest(a);
        V3 toPe = Hyperbola(b, a, normal, rp, inbound: true, SceneInk.PathNow);
        if (leaving is { } d)
            Hyperbola(b, (d - normal * V3.Dot(d, normal)).Unit() * d.Length, normal, rp, inbound: false, SceneInk.PathNow);
        Marks.Add(new SceneMark(toPe * rp, at.Air != V3.Zero ? "AIR PASS" : at.Dv > 1.0 ? "PE BURN" : "PE", at.Dv > 1.0 || at.Air != V3.Zero ? SceneInk.Burn : SceneInk.Orbit));
        Eye = Side(normal);
    }

    private void Captured(PlanBody b, PlanEvent e, V3 toPe, V3 normal, double pe)
    {
        double ap = Math.Max(e.Ap, pe);
        Ellipse(b, toPe, normal, pe, ap, SceneInk.Orbit);
        if (e.Lowers)
            Ellipse(b, toPe, normal, Math.Min(e.Pe, e.FinalAp), e.FinalAp, SceneInk.Target);
        else if (e.Dips)
            Ellipse(b, toPe, normal, Math.Min(e.Pe, e.Ap), ap, SceneInk.Target);
        Marks.Add(new SceneMark(toPe * (b.Radius + pe), e.Means == Means.Air ? "AIR PASS" : "CAPTURE BURN", SceneInk.Burn));
        Extent = Math.Clamp(b.Radius + 0.55 * ap, 2.4 * b.Radius, 7.0 * b.Radius);
        Eye = Side(normal);
    }

    private void Landing(PlanBody b, PlanEvent e, Landing land)
    {
        V3 v = land.Arrival, site = land.Site?.P ?? PlanCosts.Direction(Spin + e.Lon, e.Lat);
        Extent = 1.7 * b.Radius;
        if (land.Orbit is { } o)
        {
            V3 n = o.Pass.Normal;
            Ellipse(b, o.ToPeriapsis, n, o.Pe, o.Ap, SceneInk.Orbit);
            if (!land.FromMoon)
                Hyperbola(b, v, n, b.Radius + o.Pe, inbound: true, SceneInk.PathNow, whole: true);
            else if (land.Arc is { } from)
            {
                V3 toPe = Arc(from, b.Radius);
                Rest(toPe, from.W, from.E, from.P, from.P / (1.0 + from.E), from.Far, 1);
            }
            Marks.Add(new SceneMark(o.ToPeriapsis * (b.Radius + o.Pe), "CAPTURE BURN", SceneInk.Burn));
            Extent = Math.Clamp(b.Radius + 0.6 * o.Ap, 1.4 * b.Radius, 2.6 * b.Radius) * 1.2;
            Lines.Add(new SceneLine(GroundTrack(b, o), SceneInk.Track, Dashed: true, Ground: Spin));
            Eye = (site + Side(n) * 0.75 - v.Unit() * 0.2).Unit();
        }
        else if (land.Arc is { } arc)
        {
            Arc(arc, b.Radius);
            Eye = (site - v.Unit() * 0.55 + V3.UnitZ * 0.25).Unit();
        }
        else if (land.Mode == LandingMode.Direct)
        {
            double fpa = land.Site?.Fpa ?? land.Angles.To;
            var ring = new V3[Steps + 1];
            for (int i = 0; i <= Steps; i++)
                ring[i] = PlanCosts.RingPoint(b, v, fpa, 2.0 * Math.PI * i / Steps, land.Angles.Glide) * (b.Radius * 1.003);
            Lines.Add(new SceneLine(ring, SceneInk.Target, Ground: Spin));
            if (land.Site != null)
            {
                EntryConic c = PlanCosts.Entry(b, v.Length, fpa);
                V3 back = -v.Unit(), normal = V3.Cross(back, site).Unit();
                double ni = Math.Acos(-1.0 / c.E);
                V3 toPe = back * Math.Cos(ni) + V3.Cross(normal, back) * Math.Sin(ni);
                Passes.Add(new PlanPass(b.Mu, v, normal, toPe, c.P / (1.0 + c.E), Inbound: true));
                double start = -Math.Min(ni * 0.999, Acos((c.P / (6.0 * b.Radius) - 1.0) / c.E));
                Lines.Add(new SceneLine(Sweep(toPe, V3.Cross(normal, toPe), c.E, c.P, start, -Acos((c.P / (b.Radius + b.EntryAlt) - 1.0) / c.E)), SceneInk.PathNow, Leg: _into));
            }
            Eye = (site - v.Unit() * 0.55 + V3.UnitZ * 0.25).Unit();
        }
        Marks.Add(new SceneMark(site * b.Radius, e.Site.Length > 0 ? e.Site : "SITE", SceneInk.Site, Ground: Spin));
    }

    private void Meeting(PlanSystem system, PlanBody b, PlanEvent e, PlanStop at, Meeting m, PlanLeg? into)
    {
        PlanBody craft = system[e.Craft];
        V3 target = craft.NormalInParent, p = m.ToPeriapsis;
        Circle(target, m.Radius, SceneInk.Target);
        Extent = Math.Max(2.4 * b.Radius, 1.1 * Math.Max(m.ApRadius, m.Radius));
        if (!m.FromMoon && m.Arrival.Length > 0.0)
            Hyperbola(b, m.Arrival, m.Normal, m.Radius, inbound: true, SceneInk.PathNow, whole: true);
        else if (m.FromMoon && into != null)
            FromMoon(b, into);
        if (!m.AtNode && m.ApRadius > 0.0)
        {
            double ec = (m.ApRadius - m.Radius) / (m.ApRadius + m.Radius), q = m.Radius * (1.0 + ec);
            Lines.Add(new SceneLine(Sweep(p, V3.Cross(m.Normal, p), ec, q, 0.0, Math.PI), SceneInk.Orbit));
            Lines.Add(new SceneLine(Sweep(p, V3.Cross(target, p), ec, q, Math.PI, 2.0 * Math.PI), SceneInk.Orbit));
            Marks.Add(new SceneMark(p * -m.ApRadius, "PLANE CHANGE", SceneInk.Burn));
        }
        Marks.Add(new SceneMark(p * m.Radius, "CAPTURE, RENDEZVOUS", SceneInk.Burn));
        Marks.Add(new SceneMark(b.ToBody(craft.Orbit.At(at.T).R), craft.Name + " AT CAPTURE", SceneInk.Target));
        Eye = Side(target);
    }

    #endregion

    #region Lines

    private static V3 Conic(V3 toPe, V3 along, double e, double p, double nu) => (toPe * Math.Cos(nu) + along * Math.Sin(nu)) * (p / (1.0 + e * Math.Cos(nu)));

    private static V3[] Sweep(V3 toPe, V3 along, double e, double p, double from, double to)
    {
        var points = new V3[Steps + 1];
        for (int i = 0; i <= Steps; i++)
            points[i] = Conic(toPe, along, e, p, from + (to - from) * i / Steps);
        return points;
    }

    private void Circle(V3 normal, double r, SceneInk ink)
    {
        V3 u = Basis(normal).U;
        Lines.Add(new SceneLine(Sweep(u, V3.Cross(normal, u), 0.0, r, 0.0, 2.0 * Math.PI), ink));
    }

    private void Ellipse(PlanBody b, V3 toPe, V3 normal, double pe, double ap, SceneInk ink)
    {
        double rp = b.Radius + pe, ra = b.Radius + ap, e = (ra - rp) / (ra + rp);
        Lines.Add(new SceneLine(Sweep(toPe, V3.Cross(normal, toPe), e, rp * (1.0 + e), 0.0, 2.0 * Math.PI), ink));
    }

    /// <summary>The coast to or from periapsis with this velocity far away. Returns the direction to periapsis.</summary>
    /// <param name="whole">Also shows the rest of the pass, out to the sphere of influence and past periapsis, where the craft goes without a burn.</param>
    private V3 Hyperbola(PlanBody b, V3 v, V3 normal, double rp, bool inbound, SceneInk ink, bool dashed = false, bool whole = false)
    {
        double e = 1.0 + rp * V3.Dot(v, v) / b.Mu, p = rp * (1.0 + e), ni = Math.Acos(-1.0 / e);
        V3 far = inbound ? -v.Unit() : v.Unit(), side = V3.Cross(normal, far);
        V3 toPe = far * Math.Cos(ni) + side * (inbound ? Math.Sin(ni) : -Math.Sin(ni));
        double end = Math.Min(ni * 0.999, Acos((p / (12.0 * Math.Max(rp, b.Radius)) - 1.0) / e));
        Lines.Add(new SceneLine(Sweep(toPe, V3.Cross(normal, toPe), e, p, inbound ? -end : 0.0, inbound ? 0.0 : end), ink, dashed, inbound ? _into : _away));
        Passes.Add(new PlanPass(b.Mu, v, normal, toPe, rp, inbound));
        if (whole)
        {
            double near = 12.0 * Math.Max(rp, b.Radius), sphere = b.Sphere > 0.0 ? b.Sphere : b.Hill is > 0.0 and < 1e11 ? b.Hill : 5.0 * near;
            Rest(toPe, normal, e, p, near, sphere, -1);
            Rest(toPe, normal, e, p, rp, Math.Max(near, sphere), 1);
        }
        return toPe;
    }

    /// <summary>A part of the way in that the main line leaves out, faint, between two distances.</summary>
    /// <param name="side">-1 before periapsis, 1 past it.</param>
    private void Rest(V3 toPe, V3 normal, double e, double p, double from, double to, int side)
    {
        if (!(to > from) || !(e > 1e-6))
            return;
        // Even steps in the angle near the body and in the distance farther out, so the dashes stay short at every scale.
        double first = Acos((p / from - 1.0) / e), near = Math.Min(to, Math.Max(from, 4.0 * p / (1.0 + e))), turn = Acos((p / near - 1.0) / e);
        V3 along = V3.Cross(normal, toPe);
        var points = new List<V3>();
        for (int i = 0; i < Steps; i++)
            points.Add(Conic(toPe, along, e, p, side * (first + (turn - first) * i / Steps)));
        for (int i = 0; i <= Steps * 2; i++)
            points.Add(Conic(toPe, along, e, p, side * Acos((p / (near * Math.Pow(to / near, i / (Steps * 2.0))) - 1.0) / e)));
        Lines.Add(new SceneLine(points.ToArray(), SceneInk.Path, Dashed: true, Leg: _into));
    }

    /// <summary>A coast from or to a moon, the whole way.</summary>
    private void Near(PlanBody b, PlanLeg leg, int index)
    {
        Lines.Add(new SceneLine(leg.Whole(Steps * 8).Select(b.ToBody).ToArray(), SceneInk.PathNow, Leg: index));
    }

    /// <summary>The way in from a moon, and on past periapsis: without the capture burn the craft climbs back out as far as the moon.</summary>
    private void FromMoon(PlanBody b, PlanLeg into)
    {
        Near(b, into, _into);
        double rp = into.To.Length, e = rp * into.PeSpeed * into.PeSpeed / b.Mu - 1.0;
        Rest(b.ToBody(into.ToPeriapsis), b.ToBody(into.Meet?.Normal ?? into.Normal), e, rp * (1.0 + e), rp, into.From.Length, 1);
    }

    private V3 Arc(BodyArc arc, double radius)
    {
        // From the far end inward: the far anomaly counts back from periapsis.
        V3 along = V3.Cross(arc.W, arc.U), toPe = arc.U * Math.Cos(arc.FarAnomaly) + along * Math.Sin(arc.FarAnomaly);
        double start = arc.Far > 12.0 * radius && arc.E > 0.0 ? Math.Min(arc.FarAnomaly, Acos((arc.P / (12.0 * radius) - 1.0) / arc.E)) : arc.FarAnomaly;
        Lines.Add(new SceneLine(Sweep(toPe, V3.Cross(arc.W, toPe), arc.E, arc.P, -start, -arc.NearAnomaly), SceneInk.PathNow, Leg: _into));
        return toPe;
    }

    private static V3[] GroundTrack(PlanBody b, SiteOrbit o)
    {
        const int Count = 300;
        double from = Math.Max(o.CaptureAt, o.PassAt - o.Period);
        V3 along = V3.Cross(o.Pass.Normal, o.ToPeriapsis);
        var track = new V3[Count + 1];
        for (int i = 0; i <= Count; i++)
        {
            double t = from + (o.PassAt - from) * i / Count, nu = TrueAnomaly(o.E, Turn(2.0 * Math.PI * (t - o.CaptureAt) / o.Period, 2.0 * Math.PI));
            V3 d = o.ToPeriapsis * Math.Cos(nu) + along * Math.Sin(nu);
            // Where the ground under the craft is by the time of the pass.
            double turn = (b.Spin(o.PassAt) - b.Spin(t)) * Deg, c = Math.Cos(turn), s = Math.Sin(turn);
            track[i] = new V3(d.X * c - d.Y * s, d.X * s + d.Y * c, d.Z) * (b.Radius * 1.004);
        }
        return track;
    }

    // A little off the axis, so an orbit seen from above still shows its tilt.
    private static V3 Side(V3 normal)
    {
        V3 n = normal.Z < 0.0 ? -normal : normal;
        return (n + Basis(n).U * 0.45).Unit();
    }

    #endregion
}

/// <summary>Turns directions of a scene into the plane of the screen: X right, Y up, and Z toward the eye.</summary>
public readonly struct SceneCamera
{
    private readonly V3 _right, _up, _eye;

    public SceneCamera(double yawDeg, double pitchDeg)
    {
        _eye = PlanCosts.Direction(yawDeg, Math.Clamp(pitchDeg, -89.0, 89.0));
        _right = V3.Cross(V3.UnitZ, _eye).Unit();
        _up = V3.Cross(_eye, _right);
    }

    public V3 See(V3 p) => new(V3.Dot(p, _right), V3.Dot(p, _up), V3.Dot(p, _eye));

    /// <summary>The direction to the point of a globe of radius 1 under a point of the screen, or null beside it.</summary>
    public V3? Touch(double x, double y)
    {
        double z = 1.0 - x * x - y * y;
        return z < 0.0 ? null : _right * x + _up * y + _eye * Math.Sqrt(z);
    }

    public static (double Yaw, double Pitch) Aim(V3 eye) => (Longitude(eye), Asin(eye.Unit().Z) / Deg);
}

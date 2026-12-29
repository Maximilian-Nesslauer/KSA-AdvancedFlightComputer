using System;
using System.Collections.Generic;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>
/// Draws the open stage on the map of the game. A map of coasts stands about the real star or planet, with the bodies where they are now and marks where they will be. An event stands about its real body and
/// turns with its ground, so that places on it are right, though the sun of the game is the one of now.
/// </summary>
internal static class PlannerMapOverlay
{
    private static PlanScene? _scene;
    private static (int Version, string View) _sceneOf;
    private static readonly List<ScreenRect> _labels = new();

    // From the frame of the scene, in km, to the screen.
    private readonly struct Lens
    {
        private readonly Camera _camera;
        private readonly double3 _centreEcl, _centreEgo, _x, _y, _z;
        private readonly double _radius;
        private readonly float2 _origin;

        /// <param name="body">Whose frame the scene is in, or null for one with the axes of the ecliptic.</param>
        /// <param name="turnDeg">How far the body has turned from the scene.</param>
        /// <param name="radius">Of the body that hides what is behind it, km.</param>
        public Lens(IGameViewport viewport, double3 centreEcl, PlanBody? body, double turnDeg, double radius)
        {
            _camera = viewport.GetCamera();
            _origin = viewport.Position;
            _centreEcl = centreEcl;
            _centreEgo = _camera.EclToEgo(centreEcl);
            _radius = radius * 1000.0;
            double c = Math.Cos(turnDeg * PlanMath.Deg), s = Math.Sin(turnDeg * PlanMath.Deg);
            V3 x = new(c, s, 0.0), y = new(-s, c, 0.0), z = V3.UnitZ;
            _x = Unpack(body?.FromBody(x) ?? new V3(1.0, 0.0, 0.0));
            _y = Unpack(body?.FromBody(y) ?? new V3(0.0, 1.0, 0.0));
            _z = Unpack(body?.FromBody(z) ?? V3.UnitZ);
        }

        public double3 Turn(V3 v) => _x * v.X + _y * v.Y + _z * v.Z;

        /// <returns>False behind the camera, and behind the body.</returns>
        public bool See(V3 km, out float2 at)
        {
            double3 ecl = _centreEcl + Turn(km) * 1000.0, ego = _camera.EclToEgo(ecl);
            at = default;
            if (!(_camera.EgoToClip(ego).W > 0.001f))
                return false;
            at = _origin + _camera.EclToScreen(ecl, false);
            if (!float.IsFinite(at.X) || !float.IsFinite(at.Y) || Math.Abs(at.X) > 1e6f || Math.Abs(at.Y) > 1e6f)
                return false;
            double along = double3.Dot(_centreEgo, ego) / ego.LengthSquared();
            return !(along > 0.0 && along < 1.0 && (ego * along - _centreEgo).Length() < _radius * 0.999);
        }

        /// <summary>The direction from the body to its ground under a point of the screen, in the frame of the scene, or null beside it.</summary>
        public V3? Ground(float2 screen)
        {
            double3 ray = _camera.ScreenToEgoRay(screen - _origin).Direction;
            double along = double3.Dot(ray, _centreEgo), gap = _centreEgo.LengthSquared() - along * along, half = _radius * _radius - gap;
            if (!(along > 0.0) || half < 0.0)
                return null;
            double3 p = ray * (along - Math.Sqrt(half)) - _centreEgo;
            return new V3(double3.Dot(p, _x), double3.Dot(p, _y), double3.Dot(p, _z)).Unit();
        }

        private static double3 Unpack(V3 v) => new(v.X, v.Y, v.Z);
    }

    /// <param name="free">The part of the screen no window covers.</param>
    public static void Draw(IGameViewport viewport, in ScreenRect free, float sideWidth)
    {
        if (PlannerSession.Plan is not { } plan || PlannerSession.System is not { } system)
            return;
        PlanSolution? s = PlannerView.Shown is { Ok: true } ok ? ok : null;
        int e = PlannerSession.EventOfPage, leg = PlannerSession.LegOfPage;
        // Without a solution an event has no geometry, so the map of the plan stands in.
        bool isEvent = e >= 0 && s != null;
        PlanBody? centre = isEvent ? system[plan.Events[e].Body] is { Craft: true } craft ? craft.Parent : system[plan.Events[e].Body] : PlannerView.CentreOf(s, leg);
        string view = (isEvent ? "E" + e + plan.Events[e].Body : leg >= 0 ? "L" + leg : "MAP") + "/" + (centre?.Name ?? "");
        if (_scene == null || _sceneOf != (PlannerSession.Version, view))
        {
            _scene = isEvent ? PlanScene.Event(system, s!, e, PlannerSession.Launch) : PlanScene.Map(system, plan, s, centre, leg, PlannerSession.Launch);
            _sceneOf = (PlannerSession.Version, view);
        }
        if (Universe.CurrentSystem?.Get(centre?.Name ?? system.Star) is not { } real || real is not IFollowable body)
            return;

        bool globe = _scene.Radius > 0.0;
        var lens = new Lens(viewport, real.GetPositionEcl(), globe ? centre : null, globe ? centre!.Spin(PlannerFrame.Now) - _scene.Spin : 0.0, centre?.Radius ?? 0.0);
        double reach = _scene.Extent;
        if (globe && _scene.Passes.Count > 0)
            reach = Math.Max(reach, 1.25 * _scene.Passes[0].Miss);
        // The first solution of a plan shows where it goes, so the camera looks again then.
        PlannerMap.Look(viewport, new PlannerMap.View(view + (leg < 0 && !isEvent ? plan.Events.Count + (s != null ? "+" : "-") : ""), body, lens.Turn(_scene.Eye), reach * 1000.0), sideWidth);

        ImDrawListPtr dl = ImGuiHelper.GetMainOverlayDrawList();
        ConsoleStyle.EnsureInitialized();
        _labels.Clear();
        ConsoleUi.PushSmall();
        try
        {
            if (globe)
                DrawSun(dl, in lens, _scene);
            foreach (SceneLine line in _scene.Lines)
                Polyline(dl, in lens, line);
            if (globe && _scene.Passes.Count > 0)
                DrawPlane(dl, in lens, _scene.Passes[0], centre!.Radius);
            FrameCorners(dl, in lens, in free, PlannerReadouts.Of(system, plan, s, isEvent ? e : -1, leg, _scene));
            if (globe)
                DrawEvent(dl, in lens, system, s!, e, _scene);
            else
                DrawMap(dl, in lens, system, s, leg, centre, _scene, pickBodies: e < 0 && leg < 0);
        }
        finally
        {
            ConsoleStyle.PopFont();
        }
        if (globe && plan.Events[e].Then == Outcome.Ground && Clicked() && lens.Ground(ImGui.GetMousePos()) is { } ground)
        {
            (double lat, double lon) = PlanPass.Ground(ground, _scene.Spin);
            PlannerView.MoveSite(e, lat, lon);
        }
    }

    public static void Reset() => _scene = null;

    // A click that no window took.
    private static bool Clicked() => ImGui.IsMouseClicked(ImGuiMouseButton.Left) && !ImGui.GetIO().WantCaptureMouse;

    #region Map

    private static void DrawMap(ImDrawListPtr dl, in Lens lens, PlanSystem system, PlanSolution? s, int leg, PlanBody? centre, PlanScene scene, bool pickBodies)
    {
        float scale = ImGuiHelper.InterfaceScale;
        float2 mouse = ImGui.GetMousePos();
        bool click = Clicked();
        int page = -1;
        string added = "";
        double now = PlannerFrame.Now;
        foreach (SceneMark mark in scene.Marks)
        {
            if (mark.Event >= 0)
            {
                if (!lens.See(mark.At, out float2 at))
                    continue;
                Rgb ink = leg < 0 || mark.Event == leg || mark.Event == leg + 1 ? Palette.Plan : Palette.Dim;
                Glyphs.Ring(dl, at, 7f * scale, ink.Solid, 1.5f * scale);
                Glyphs.Dot(dl, at, 2.5f * scale, ink.Solid);
                if (s != null)
                {
                    if (mark.Event > 0 && s.Legs[mark.Event - 1] is { Arriving: { } into } last && last.Centre == centre)
                        Arrow(dl, in lens, mark.At, into, scene.Extent, at, Palette.Leg(mark.Event - 1).Solid);
                    if (mark.Event < s.Plan.Last && s.Legs[mark.Event] is { Leaving: { } away } next && next.Centre == centre)
                        Arrow(dl, in lens, mark.At, away, scene.Extent, at, Palette.Leg(mark.Event).Solid);
                    bool full = leg < 0 || mark.Event == leg || mark.Event == leg + 1;
                    Label(dl, at, mark.Label.ToUpperInvariant(), Palette.Text, full ? PlannerReadouts.Stop(s, mark.Event) : Array.Empty<string>());
                }
                if (click && Near(mouse, at, 14f * scale))
                    page = 2 * mark.Event + 1;
                continue;
            }
            if (mark.Leg >= 0)
            {
                if (s?.Legs[mark.Leg].Burn is not { } burn || !lens.See(mark.At, out float2 at))
                    continue;
                bool full = leg < 0 || mark.Leg == leg;
                Glyphs.Diamond(dl, at, 6f * scale, full ? Palette.Leg(mark.Leg).Solid : Palette.Leg(mark.Leg).A(0.6f));
                if (full)
                    Arrow(dl, in lens, mark.At, burn.Change, scene.Extent, at, Palette.Plan.Solid);
                Label(dl, at, mark.Label, full ? Palette.Leg(mark.Leg) : Palette.Dim, full ? PlannerReadouts.Burn(s.Legs[mark.Leg], burn) : Array.Empty<string>());
                if (click && Near(mouse, at, 14f * scale))
                    page = 2 * mark.Leg + 2;
                continue;
            }
            if (mark.Body.Length == 0 || system.Find(mark.Body) is not { } body || !lens.See(body.Orbit.At(now).R, out float2 place))
                continue;
            Glyphs.Dot(dl, place, 3f * scale, (body.Craft ? Palette.Target : Palette.Dim).Solid);
            Label(dl, place, body.Name.ToUpperInvariant(), Palette.Dim, Array.Empty<string>());
            if (click && Near(mouse, place, 12f * scale))
                added = body.Name;
        }
        for (int i = 0; s != null && i < s.Legs.Count; i++)
        {
            PlanLeg coast = s.Legs[i];
            if (coast.Centre != centre || !lens.See(coast.Middle(), out float2 middle))
                continue;
            Label(dl, middle, PlannerText.Page(2 * i + 2, "") + "  " + PlannerView.Time(s, i), i == leg || leg < 0 ? Palette.Leg(i) : Palette.Dim, Array.Empty<string>());
        }
        if (page >= 0)
            PlannerView.Open(page);
        else if (added.Length > 0 && pickBodies)
            PlannerView.AddBody(added);
    }

    private static bool Near(float2 a, float2 b, float r) => (a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y) < r * r;

    #endregion

    #region Event

    private static void DrawEvent(ImDrawListPtr dl, in Lens lens, PlanSystem system, PlanSolution s, int index, PlanScene scene)
    {
        float scale = ImGuiHelper.InterfaceScale;
        foreach (PlanPass pass in scene.Passes)
        {
            // The arrow stands on the hyperbola near the edge of the picture.
            double e = pass.Eccentricity, p = pass.PeRadius * (1.0 + e), r = Math.Max(1.6 * pass.PeRadius, 0.85 * Math.Max(scene.Extent, 1.2 * pass.Miss));
            double nu = PlanMath.Acos((p / r - 1.0) / e) * (pass.Inbound ? -1.0 : 1.0);
            V3 along = pass.Prograde, at = (pass.ToPeriapsis * Math.Cos(nu) + along * Math.Sin(nu)) * r, flight = (along * (e + Math.Cos(nu)) - pass.ToPeriapsis * Math.Sin(nu)).Unit();
            if (!lens.See(at, out float2 place))
                continue;
            Rgb ink = Palette.Leg(pass.Inbound ? index - 1 : index);
            Arrow(dl, in lens, at, flight, scene.Extent, place, ink.Solid);
            (double ra, double dec) = pass.Asymptote;
            Label(dl, place, (pass.Inbound ? "V INF IN " : "V INF OUT ") + PlannerText.SpeedKm(pass.Speed.Length), ink,
                new[] { "RA " + Fmt.Deg(ra) + "  DEC " + Fmt.Deg(dec) });
        }
        foreach (SceneMark mark in scene.Marks)
        {
            if (!lens.See(mark.At, out float2 at))
                continue;
            switch (mark.Ink)
            {
                case SceneInk.Burn:
                    Glyphs.Diamond(dl, at, 5f * scale, Palette.Plan.Solid);
                    foreach (PlanPass pass in scene.Passes)
                    {
                        // The burn of a capture points back.
                        if ((pass.ToPeriapsis * pass.PeRadius - mark.At).Length < 1e-3 * pass.PeRadius)
                        {
                            Arrow(dl, in lens, mark.At, pass.Inbound && s.Plan.Events[index].Then != Outcome.PassOn ? -pass.Prograde : pass.Prograde, scene.Extent, at, Palette.Plan.Solid);
                            break;
                        }
                    }
                    break;
                case SceneInk.Site:
                    Glyphs.Site(dl, at, 6f * scale, Palette.Target.Solid, 1.5f * scale);
                    break;
                default:
                    Glyphs.Dot(dl, at, 3f * scale, (mark.Ink == SceneInk.Target ? Palette.Target : Palette.Text).Solid);
                    break;
            }
            Label(dl, at, mark.Label.ToUpperInvariant(), mark.Ink == SceneInk.Burn ? Palette.Plan : Palette.Text, PlannerReadouts.Mark(system, s, index, scene, mark));
        }
    }

    // The plane through the centre of the body, square to the asymptote, with the axes T and R and the aim point.
    private static void DrawPlane(ImDrawListPtr dl, in Lens lens, PlanPass pass, double radius)
    {
        float scale = ImGuiHelper.InterfaceScale;
        double half = 1.15 * Math.Max(pass.Miss, 1.2 * radius);
        V3 t = pass.T, r = pass.R, b = pass.B;
        ImColor8 edge = Palette.QAlpha.A(0.55f), axis = Palette.QAlpha.Solid;
        V3[] corners = { (t + r) * half, (r - t) * half, (t + r) * -half, (t - r) * half, (t + r) * half };
        for (int i = 1; i < corners.Length; i++)
            Segment(dl, in lens, corners[i - 1], corners[i], edge, 1f * scale);
        Segment(dl, in lens, V3.Zero, t * half, axis, 1f * scale);
        Segment(dl, in lens, V3.Zero, r * half, axis, 1f * scale);
        Segment(dl, in lens, V3.Zero, b, Palette.Target.Solid, 2f * scale);
        // The asymptote, from far away to the plane, or from the plane on.
        Polyline(dl, in lens, new SceneLine(Line(b, b + pass.Along * (pass.Inbound ? -3.0 * half : 3.0 * half), 64), SceneInk.Target, Dashed: true));
        if (lens.See(t * half, out float2 tAt))
            Label(dl, tAt, "T", Palette.QAlpha, Array.Empty<string>());
        if (lens.See(r * half, out float2 rAt))
            Label(dl, rAt, "R", Palette.QAlpha, Array.Empty<string>());
        if (!lens.See(b, out float2 bAt))
            return;
        Glyphs.Cross(dl, bAt, 5f * scale, Palette.Target.Solid, 1.5f * scale);
        Label(dl, bAt, "B " + Fmt.Km(pass.Miss), Palette.Target, new[] { "B.T " + Fmt.Km(pass.BT), "B.R " + Fmt.Km(pass.BR) });
    }

    // The light at the event is not the light of the map, which is the one of now.
    private static void DrawSun(ImDrawListPtr dl, in Lens lens, PlanScene scene)
    {
        V3 sun = scene.Sun, u = V3.Cross(sun, Math.Abs(sun.Z) < 0.9 ? V3.UnitZ : new V3(1.0, 0.0, 0.0)).Unit(), w = V3.Cross(sun, u);
        var ring = new V3[97];
        for (int i = 0; i < ring.Length; i++)
            ring[i] = (u * Math.Cos(i * Math.PI / 48.0) + w * Math.Sin(i * Math.PI / 48.0)) * (scene.Radius * 1.003);
        Polyline(dl, in lens, new SceneLine(ring, SceneInk.Sun, Dashed: true));
        V3 tip = sun * (1.5 * scene.Radius);
        Segment(dl, in lens, sun * (1.05 * scene.Radius), tip, SunInk.Solid, 1.25f * ImGuiHelper.InterfaceScale);
        if (lens.See(tip, out float2 at))
            Label(dl, at, "SUN AT EVENT", SunInk, Array.Empty<string>());
    }

    #endregion

    #region Frame

    /// <summary>The text of the frame against that of a row on a page. It lies on space or on a body, so it is larger and whiter than a legend.</summary>
    private const float FrameScale = 0.95f;
    private static Rgb FrameKey => new(196, 204, 212);
    private static Rgb FrameValue => new(255, 255, 255);

    // Text at the corners of a frame that is not drawn, about the body and inside the free part of the screen.
    private static void FrameCorners(ImDrawListPtr dl, in Lens lens, in ScreenRect free, FrameText text)
    {
        ConsoleStyle.PushLabelFont(FrameScale);
        float scale = ImGuiHelper.InterfaceScale;
        float2 centre = lens.See(V3.Zero, out float2 seen) ? seen : new float2(free.X + free.W * 0.5f, free.Y + free.H * 0.5f);
        float halfW = Math.Min(free.W * 0.5f, 0.62f * free.H), halfH = free.H * 0.5f;
        float left = Math.Clamp(centre.X - halfW, free.X, Math.Max(free.X, free.X + free.W - 2f * halfW)), top = Math.Clamp(centre.Y - halfH, free.Y, Math.Max(free.Y, free.Y + free.H - 2f * halfH));
        float right = left + 2f * halfW, bottom = top + 2f * halfH, line = ImGui.GetFontSize() + 4f * scale;
        Corner(dl, text.TopLeft, left, top, line, rightSide: false);
        Corner(dl, text.TopRight, right, top, line, rightSide: true);
        Corner(dl, text.BottomLeft, left, bottom - text.BottomLeft.Count * line, line, rightSide: false);
        Corner(dl, text.BottomRight, right, bottom - text.BottomRight.Count * line, line, rightSide: true);
        ConsoleStyle.PopFont();
    }

    private static void Corner(ImDrawListPtr dl, List<(string Key, string Value)> rows, float x, float y, float line, bool rightSide)
    {
        if (rows.Count == 0)
            return;
        float gap = 10f * ImGuiHelper.InterfaceScale, keys = 0f, values = 0f;
        foreach ((string key, string value) in rows)
        {
            keys = Math.Max(keys, ImGui.CalcTextSize(key).X);
            values = Math.Max(values, ImGui.CalcTextSize(value).X);
        }
        float start = rightSide ? x - keys - gap - values : x;
        for (int i = 0; i < rows.Count; i++)
        {
            Write(dl, new float2(start, y + i * line), FrameKey, rows[i].Key);
            Write(dl, new float2(start + keys + gap, y + i * line), FrameValue, rows[i].Value);
        }
        _labels.Add(new ScreenRect(start, y, keys + gap + values, rows.Count * line));
    }

    #endregion

    #region Lines and labels

    private static Rgb SunInk => new(255, 226, 140);

    private static (ImColor8 Color, float Thick) Stroke(SceneLine line) => line.Ink switch
    {
        SceneInk.PathNow => ((line.Leg < 0 ? Palette.Plan : Palette.Leg(line.Leg)).Solid, 2.5f),
        SceneInk.Path => ((line.Leg < 0 ? Palette.Plan : Palette.Leg(line.Leg)).A(0.55f), 1.5f),
        SceneInk.Orbit => (Palette.Text.Solid, 1.5f),
        SceneInk.Target => (Palette.Target.A(0.85f), 1.25f),
        SceneInk.Track => (Palette.Dim.Solid, 1f),
        SceneInk.Sun => (SunInk.A(0.6f), 1f),
        _ => (Palette.Dim.A(0.5f), 1f),
    };

    private static V3[] Line(V3 a, V3 b, int steps)
    {
        var points = new V3[steps + 1];
        for (int i = 0; i <= steps; i++)
            points[i] = a + (b - a) * ((double)i / steps);
        return points;
    }

    private static void Polyline(ImDrawListPtr dl, in Lens lens, SceneLine line)
    {
        (ImColor8 color, float thick) = Stroke(line);
        bool seen = lens.See(line.Points[0], out float2 before);
        for (int i = 1; i < line.Points.Length; i++)
        {
            bool now = lens.See(line.Points[i], out float2 at);
            if (seen && now && !(line.Dashed && i % 4 >= 2))
                dl.AddLine(before, at, color, thick * ImGuiHelper.InterfaceScale);
            (seen, before) = (now, at);
        }
    }

    // In parts, so the body can hide some of it.
    private static void Segment(ImDrawListPtr dl, in Lens lens, V3 a, V3 b, ImColor8 color, float thick)
    {
        const int Parts = 24;
        bool seen = lens.See(a, out float2 before);
        for (int i = 1; i <= Parts; i++)
        {
            bool now = lens.See(a + (b - a) * ((double)i / Parts), out float2 at);
            if (seen && now)
                dl.AddLine(before, at, color, thick);
            (seen, before) = (now, at);
        }
    }

    // An arrow of one length on the screen, whatever the zoom. It shrinks as it points at the camera.
    private static void Arrow(ImDrawListPtr dl, in Lens lens, V3 from, V3 along, double extent, float2 at, ImColor8 color)
    {
        if (!lens.See(from + along.Unit() * (extent * 0.02), out float2 tip))
            return;
        float dx = tip.X - at.X, dy = tip.Y - at.Y, size = MathF.Sqrt(dx * dx + dy * dy), scale = ImGuiHelper.InterfaceScale;
        if (!(size > 0.01f))
            return;
        dx /= size;
        dy /= size;
        float length = 46f * scale, head = 7f * scale;
        var end = new float2(at.X + dx * length, at.Y + dy * length);
        var neck = new float2(end.X - dx * head, end.Y - dy * head);
        dl.AddLine(at, neck, color, 2f * scale);
        dl.AddTriangleFilled(end, new float2(neck.X - dy * head * 0.55f, neck.Y + dx * head * 0.55f), new float2(neck.X + dy * head * 0.55f, neck.Y - dx * head * 0.55f), color);
    }

    // Beside the point, in the first of a few places that is still free.
    private static void Label(ImDrawListPtr dl, float2 at, string title, Rgb ink, string[] lines)
    {
        if (title.Length == 0)
            return;
        float scale = ImGuiHelper.InterfaceScale, line = ImGui.GetFontSize() + 2f * scale, gap = 11f * scale;
        float w = ImGui.CalcTextSize(title).X, h = line * (1 + lines.Length);
        foreach (string text in lines)
            w = Math.Max(w, ImGui.CalcTextSize(text).X);
        ScreenRect box = default;
        for (int i = 0; i < 12; i++)
        {
            float x = i % 2 == 0 ? at.X + gap : at.X - gap - w, y = at.Y - line * 0.5f + (i / 4 % 2 == 0 ? 1f : -1f) * (i / 2 % 2 == 0 ? 0f : h * 0.6f) + (i >= 4 ? (i < 8 ? -h - gap : h + gap) : 0f);
            box = new ScreenRect(x, y, w, h);
            if (!Taken(in box))
                break;
        }
        _labels.Add(box);
        Write(dl, new float2(box.X, box.Y), ink, title);
        for (int i = 0; i < lines.Length; i++)
            Write(dl, new float2(box.X, box.Y + line * (i + 1)), Palette.Text, lines[i]);
    }

    private static bool Taken(in ScreenRect box)
    {
        foreach (ScreenRect other in _labels)
        {
            if (box.X < other.X + other.W && other.X < box.X + box.W && box.Y < other.Y + other.H && other.Y < box.Y + box.H)
                return true;
        }
        return false;
    }

    private static void Write(ImDrawListPtr dl, float2 at, Rgb ink, string text)
    {
        dl.AddText(at + new float2(1f, 1f), Palette.Shadow, text);
        dl.AddText(at, ink.Solid, text);
    }

    #endregion
}

using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Pictures;

/// <summary>What the player clicked in a picture of the mission planner.</summary>
internal readonly record struct PlannerClick(int Event, string Body, V3? Ground, int Leg = -1)
{
    public static readonly PlannerClick None = new(-1, "", null);
}

/// <summary>The craft on a picture, km in its frame.</summary>
/// <param name="Body">Where the body is that it is at, or null.</param>
/// <param name="AtBody">The label while it is too close to that body to have its own place.</param>
internal readonly record struct PictureCraft(V3 At, V3 Way, V3? Body, string Label, string AtBody);

/// <summary>Draws a <see cref="PlanScene"/>: a map of coasts, or a globe with an orbit about it. A drag turns it and the wheel zooms.</summary>
internal static class PlannerPicture
{
    private const double ZoomStep = 1.15;
    /// <summary>A press that moves further than this is a drag, px.</summary>
    private const float DragFrom = 4f;

    private static double _yaw = -90.0, _pitch = 58.0, _zoom = 1.0;
    private static string _aimedAt = "";
    private static float2 _last;
    private static bool _pressed, _dragged;
    private static float _travel;

    /// <param name="view">Names what is shown. The camera takes the aim of the scene when it changes, and keeps the one of the player while it stays.</param>
    public static PlannerClick Draw(PlanScene scene, string view, float height, string head, string hint, PictureCraft? craft = null)
    {
        if (view != _aimedAt)
        {
            _aimedAt = view;
            _zoom = 1.0;
            (_yaw, _pitch) = SceneCamera.Aim(scene.Eye);
        }
        using PictureScope pic = Picture.Open(height);
        PictureFrame f = pic.Frame;
        bool click = Input(in f, out bool hovered, out float2 mouse);
        var camera = new SceneCamera(_yaw, _pitch);
        double scale = 0.46 * Math.Min(f.Width, f.Height) / Math.Max(scene.Extent, 1e-6) * _zoom;
        float2 centre = f.Center;
        float2 Screen(V3 seen) => new((float)Math.Clamp(centre.X + seen.X * scale, -1e5, 1e5), (float)Math.Clamp(centre.Y - seen.Y * scale, -1e5, 1e5));
        double r2 = scene.Radius * scene.Radius;
        bool Hidden(V3 seen) => seen.Z < 0.0 && seen.X * seen.X + seen.Y * seen.Y < r2;

        if (scene.Radius > 0.0)
            Globe(in f, scene, in camera, centre, (float)(scene.Radius * scale));
        else
            f.Dl.AddCircleFilled(centre, 4f * f.Scale, SunColor);
        foreach (SceneLine line in scene.Lines)
        {
            (ImColor8 color, float thick) = Stroke(line);
            V3 before = camera.See(line.Points[0]);
            for (int i = 1; i < line.Points.Length; i++)
            {
                V3 now = camera.See(line.Points[i]);
                if (!(line.Dashed && i % 4 >= 2) && !Hidden(before) && !Hidden(now))
                    f.Dl.AddLine(Screen(before), Screen(now), color, thick * f.Scale);
                before = now;
            }
        }

        SceneMark? under = null;
        float nearest = 11f * f.Scale;
        foreach (SceneMark mark in scene.Marks)
        {
            V3 seen = camera.See(mark.At);
            float2 at = Screen(seen);
            Mark(in f, at, mark, Hidden(seen));
            if (!hovered || (mark.Event < 0 && mark.Leg < 0 && mark.Body.Length == 0))
                continue;
            float away = Math.Max(Math.Abs(mouse.X - at.X), Math.Abs(mouse.Y - at.Y));
            // An event lies on its body, and it wins there.
            if (away < nearest || (under != null && mark.Event >= 0 && under.Event < 0 && away < 11f * f.Scale))
            {
                nearest = away;
                under = mark;
            }
        }
        ConsoleUi.PushSmall();
        foreach (SceneMark mark in scene.Marks)
        {
            if (mark.Label.Length > 0)
                Picture.Text(in f, Screen(camera.See(mark.At)) + new float2(8f * f.Scale, -14f * f.Scale), mark.Label.ToUpperInvariant(), mark.Event >= 0 || mark.Ink != SceneInk.Body ? Palette.Text.Solid : Palette.Dim.Solid);
        }
        if (craft is { } own)
        {
            V3 seen = camera.See(own.At);
            Craft(in f, own, Screen(seen), own.Body is { } body ? Screen(camera.See(body)) : null, camera.See(own.Way), Hidden(seen));
        }
        ConsoleStyle.PopFont();
        float row = Picture.TextLaneHeight();
        Picture.LaneText(in f, new PicBox(f.Min.X, f.Min.Y, f.Width, row), head, Palette.Text.Solid);
        if (hovered)
            Picture.LaneText(in f, new PicBox(f.Min.X, f.Max.Y - row, f.Width, row), hint, Palette.Dim.Solid);
        if (under != null && under.Label.Length == 0)
            ConsoleUi.Tooltip(under.Body.AsSpan());

        if (!click)
            return PlannerClick.None;
        if (under != null)
            return new PlannerClick(under.Event, under.Event < 0 ? under.Body : "", null, under.Leg);
        double globe = scene.Radius * scale;
        return new PlannerClick(-1, "", globe > 0.0 ? camera.Touch((mouse.X - centre.X) / globe, (centre.Y - mouse.Y) / globe) : null);
    }

    public static void Reset()
    {
        _aimedAt = "";
        _pressed = _dragged = false;
    }

    private static ImColor8 SunColor => new(255, 226, 140, 255);

    // One button over the picture keeps a drag from moving the window. Only the wheel is taken, never the keyboard (see CanvasView).
    private static bool Input(in PictureFrame f, out bool hovered, out float2 mouse)
    {
        mouse = ImGui.GetMousePos();
        ImGui.SetCursorScreenPos(f.Min);
        bool released = ImGui.InvisibleButton("##AfcPlannerPicture"u8, new float2(Math.Max(f.Width, 1f), Math.Max(f.Height, 1f)));
        hovered = ImGui.IsItemHovered();
        bool click = false;
        if (ImGui.IsItemActive())
        {
            if (!_pressed)
            {
                _pressed = true;
                _dragged = false;
                _travel = 0f;
            }
            else
            {
                float2 moved = mouse - _last;
                _travel += Math.Abs(moved.X) + Math.Abs(moved.Y);
                _dragged |= _travel > DragFrom * f.Scale;
                if (_dragged)
                {
                    _yaw = PlanMath.Turn(_yaw - moved.X * 0.35, 360.0);
                    _pitch = Math.Clamp(_pitch + moved.Y * 0.35, -89.0, 89.0);
                }
            }
            _last = mouse;
        }
        else
        {
            click = released && !_dragged;
            _pressed = false;
        }
        if (!hovered)
            return click;
        ImGui.SetItemKeyOwner(ImGuiKey.MouseWheelY);
        ImGuiIOPtr io = ImGui.GetIO();
        float wheel = io.MouseWheel;
        if (wheel != 0f)
        {
            io.MouseWheel = 0f;
            _zoom = Math.Clamp(_zoom * Math.Pow(ZoomStep, wheel), 0.05, 2000.0);
        }
        if (ImGui.IsMouseClicked(ImGuiMouseButton.Middle))
            _aimedAt = "";
        return click;
    }

    private static (ImColor8 Color, float Thick) Stroke(SceneLine line) => line.Ink switch
    {
        SceneInk.PathNow => ((line.Leg < 0 ? Palette.Plan : Palette.Leg(line.Leg)).Solid, 2f),
        SceneInk.Path => ((line.Leg < 0 ? Palette.Plan : Palette.Leg(line.Leg)).A(0.55f), 1.25f),
        SceneInk.Orbit => (Palette.Text.Solid, 1.25f),
        SceneInk.Target => (Palette.Target.A(0.85f), 1.25f),
        SceneInk.Track => (Palette.Dim.Solid, 1f),
        _ => (Palette.Grid.Solid, 1f),
    };

    private static void Mark(in PictureFrame f, float2 at, SceneMark mark, bool hidden)
    {
        SceneInk ink = mark.Ink;
        float s = f.Scale, alpha = hidden ? 0.35f : 1f;
        switch (ink)
        {
            case SceneInk.Burn:
                Glyphs.Diamond(f.Dl, at, 5f * s, (mark.Leg < 0 ? Palette.Plan : Palette.Leg(mark.Leg)).A(alpha));
                break;
            case SceneInk.Site:
                Glyphs.Site(f.Dl, at, 6f * s, Palette.Target.A(alpha), 1.5f * s);
                break;
            case SceneInk.Target:
                Glyphs.Ring(f.Dl, at, 4f * s, Palette.Target.A(alpha), 1.5f * s);
                break;
            default:
                Glyphs.Dot(f.Dl, at, 3f * s, (ink == SceneInk.Orbit ? Palette.Text : Palette.Dim).A(alpha));
                break;
        }
    }

    private static void Craft(in PictureFrame f, in PictureCraft craft, float2 at, float2? body, V3 way, bool hidden)
    {
        float s = f.Scale, inset = 12f * s, size = (float)Math.Sqrt(way.X * way.X + way.Y * way.Y);
        float2 head = size > 1e-6f ? new float2((float)way.X / size, -(float)way.Y / size) : new float2(0f, -1f);
        string label = craft.Label;
        var on = new float2(Math.Clamp(at.X, f.Min.X + inset, f.Max.X - inset), Math.Clamp(at.Y, f.Min.Y + inset, f.Max.Y - inset));
        float dx = at.X - on.X, dy = at.Y - on.Y, off = MathF.Sqrt(dx * dx + dy * dy);
        if (off > 0.5f)
        {
            // Outside the picture: at its edge, pointing out.
            head = new float2(dx / off, dy / off);
            label = craft.AtBody;
        }
        else if (body is { } place && (at.X - place.X) * (at.X - place.X) + (at.Y - place.Y) * (at.Y - place.Y) < 196f * s * s)
        {
            // Too close to its body: above it, pointing down.
            (on, head, label) = (new float2(place.X, place.Y - 16f * s), new float2(0f, 1f), craft.AtBody);
        }
        Glyphs.Craft(f.Dl, on, head, 7f * s, Palette.Flown.A(hidden ? 0.4f : 1f), Palette.Shadow);
        Picture.Text(in f, on + new float2(8f * s, -14f * s), label, Palette.Flown.Solid);
    }

    private static void Globe(in PictureFrame f, PlanScene scene, in SceneCamera camera, float2 centre, float r)
    {
        f.Dl.AddCircleFilled(centre, r, new ImColor8(38, 46, 58, 255));
        V3 sun = camera.See(scene.Sun);
        // The night side in rows of the disc, as far as the picture reaches.
        float step = Math.Max(2f * f.Scale, r / 90f);
        float top = Math.Max(-r, f.Min.Y - centre.Y), bottom = Math.Min(r, f.Max.Y - centre.Y);
        for (float y = top; y < bottom; y += step)
        {
            double v = -(y + step * 0.5f) / r, half = Math.Sqrt(Math.Max(0.0, 1.0 - v * v));
            const int Samples = 48;
            double from = double.NaN;
            for (int i = 0; i <= Samples; i++)
            {
                double x = half * (2.0 * i / Samples - 1.0);
                bool night = i < Samples && sun.X * x + sun.Y * v + sun.Z * Math.Sqrt(Math.Max(0.0, 1.0 - x * x - v * v)) < 0.0;
                if (night && double.IsNaN(from))
                    from = x;
                else if (!night && !double.IsNaN(from))
                {
                    f.Dl.AddRectFilled(new float2(centre.X + (float)from * r, centre.Y + y), new float2(centre.X + (float)x * r, centre.Y + y + step), new ImColor8(14, 17, 23, 255), 0f);
                    from = double.NaN;
                }
            }
        }
        ImColor8 grid = Palette.Grid.A(0.75f);
        for (int lat = -60; lat <= 60; lat += 30)
            Ring(in f, in camera, centre, r, grid, k => PlanCosts.Direction(k * 7.5, lat), 48);
        for (int lon = 0; lon < 360; lon += 30)
            Ring(in f, in camera, centre, r, lon == 0 ? Palette.Dim.Solid : grid, k => PlanCosts.Direction(scene.Spin + lon, -90.0 + k * 7.5), 24);
        f.Dl.AddCircle(centre, r, Palette.Dim.Solid, 0, 1.25f * f.Scale);
    }

    private static void Ring(in PictureFrame f, in SceneCamera camera, float2 centre, float r, ImColor8 color, Func<int, V3> point, int steps)
    {
        V3 before = camera.See(point(0));
        for (int k = 1; k <= steps; k++)
        {
            V3 now = camera.See(point(k));
            if (before.Z > 0.0 && now.Z > 0.0)
                f.Dl.AddLine(centre + new float2((float)before.X, -(float)before.Y) * r, centre + new float2((float)now.X, -(float)now.Y) * r, color, 1f * f.Scale);
            before = now;
        }
    }

    #region Porkchop

    private const int Cells = 73;
    /// <summary>The ramp ends this far above the best, m/s.</summary>
    private const float Span = 3000f;
    private static PlanChart? _chart;
    private static readonly byte[] _levels = new byte[Cells * Cells];
    private static float _least;

    /// <summary>The delta-v of the plan by departure (across) and by the arrival at the second event (up). Returns the dates clicked, in days on the clock of the plan.</summary>
    public static (double Depart, double Arrive)? Porkchop(PlanChart chart, float height, double now, double depart, double arrive)
    {
        if (!ReferenceEquals(chart, _chart))
            Rasterise(chart);
        using PictureScope pic = Picture.Open(height);
        PictureFrame f = pic.Frame;
        float row = Picture.TextLaneHeight();
        PictureLanes lanes = Picture.Lanes(in f, row, bottom: row * 2f);
        PicBox plot = lanes.Plot;
        float w = plot.W / Cells, h = plot.H / Cells;
        for (int y = 0; y < Cells; y++)
        {
            for (int x = 0; x < Cells;)
            {
                byte level = _levels[y * Cells + x];
                int from = x;
                while (x < Cells && _levels[y * Cells + x] == level)
                    x++;
                if (level == byte.MaxValue)
                    continue;
                (byte r, byte g, byte b) = PorkchopRaster.CellColor(level, PorkchopRaster.NothingDims);
                f.Dl.AddRectFilled(new float2(plot.X + from * w, plot.Bottom - (y + 1) * h), new float2(plot.X + x * w, plot.Bottom - y * h), new ImColor8(r, g, b, 255), 0f);
            }
        }
        float X(double t) => plot.X + (float)((t - chart.DepartFrom) / Math.Max(chart.DepartTo - chart.DepartFrom, 1e-9)) * plot.W;
        float Y(double t) => plot.Bottom - (float)((t - chart.ArriveFrom) / Math.Max(chart.ArriveTo - chart.ArriveFrom, 1e-9)) * plot.H;
        var best = new float2(X(depart), Y(arrive));
        f.Dl.AddCircle(best, 7f * f.Scale, Palette.Shadow, 0, 3.5f * f.Scale);
        f.Dl.AddCircle(best, 7f * f.Scale, Palette.Flown.Solid, 0, 1.25f * f.Scale);

        static string When(double days) => RouteText.When(days * 86400.0);
        Picture.LaneText(in f, lanes.Head, "ARRIVAL E2 " + When(chart.ArriveFrom - now) + " TO " + When(chart.ArriveTo - now), Palette.Dim.Solid);
        var axis = new PicBox(plot.X, plot.Bottom, plot.W, row);
        Picture.LaneText(in f, in axis, When(chart.DepartFrom - now), Palette.Dim.Solid);
        Picture.LaneText(in f, in axis, "DEPARTURE", Palette.Dim.Solid, 0);
        Picture.LaneText(in f, in axis, When(chart.DepartTo - now), Palette.Dim.Solid, 1);
        Picture.LaneText(in f, new PicBox(plot.X, plot.Bottom + row, plot.W, row), Fmt.DvWhole(_least) + " TO " + Fmt.DvWhole(_least + Span), Palette.Dim.Solid);

        ImGui.SetCursorScreenPos(new float2(plot.X, plot.Y));
        bool click = ImGui.InvisibleButton("##AfcPlannerPorkchop"u8, new float2(Math.Max(plot.W, 1f), Math.Max(plot.H, 1f)));
        if (!ImGui.IsItemHovered())
            return null;
        float2 mouse = ImGui.GetMousePos();
        double u = Math.Clamp((mouse.X - plot.X) / plot.W, 0.0, 1.0), v = Math.Clamp((plot.Bottom - mouse.Y) / plot.H, 0.0, 1.0);
        double departAt = chart.DepartFrom + u * (chart.DepartTo - chart.DepartFrom), arriveAt = chart.ArriveFrom + v * (chart.ArriveTo - chart.ArriveFrom);
        float dv = Value(chart, u, v);
        ConsoleUi.Tooltip((dv < PlanChart.None ? Fmt.DvWhole(dv) + "\nDEPART " + When(departAt - now) + "\nARRIVE " + When(arriveAt - now) : "NO TRANSFER").AsSpan());
        return click && dv < PlanChart.None ? (departAt, arriveAt) : null;
    }

    private static float Value(PlanChart chart, double u, double v) => chart.Dv[(int)Math.Round(u * (chart.Rows - 1)) * chart.Columns + (int)Math.Round(v * (chart.Columns - 1))];

    private static void Rasterise(PlanChart chart)
    {
        _chart = chart;
        _least = PlanChart.None;
        foreach (float dv in chart.Dv)
            _least = Math.Min(_least, dv);
        for (int y = 0; y < Cells; y++)
        {
            for (int x = 0; x < Cells; x++)
            {
                float dv = Value(chart, (x + 0.5) / Cells, (y + 0.5) / Cells);
                _levels[y * Cells + x] = dv >= PlanChart.None ? byte.MaxValue : (byte)Math.Clamp((dv - _least) / Span * PorkchopRaster.Levels, 0f, PorkchopRaster.Levels - 1);
            }
        }
    }

    #endregion
}

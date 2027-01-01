using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>One button of a <see cref="StageMenu"/>.</summary>
/// <param name="Mark">A short word after the name, such as HOLD.</param>
/// <param name="Minor">A step between two stages, drawn smaller and dim.</param>
/// <param name="Tint">The colour of its line in the pictures, drawn along its upper edge and in its name.</param>
/// <param name="Room">The texts its width is made for, or null for its own.</param>
internal readonly record struct Stage(string Name, string Detail = "", string Status = "", string Mark = "", bool Good = false, bool Warn = false, bool Danger = false, bool Minor = false, Rgb? Tint = null, PlannerText.StageRoom? Room = null);

/// <summary>A menu of the stages of a plan: a row of joined buttons in order, one of them picked, wrapped onto more rows where there is no room.</summary>
internal static class StageMenu
{
    private static float Pad => 8f * ImGuiHelper.InterfaceScale;
    private static float Line => 3f * ImGuiHelper.InterfaceScale;

    /// <summary>Draws it over the width of the page.</summary>
    /// <returns>The stage clicked this frame, or -1.</returns>
    public static int Draw(string id, ReadOnlySpan<Stage> stages, int open)
    {
        if (stages.Length == 0)
            return -1;
        float width = ConsoleStyle.ContentAvailWidth();
        float2 origin = ImGui.GetCursorScreenPos();
        int clicked = DrawAt(id, stages, open, origin, width, centred: false, out float2 size);
        ImGui.SetCursorScreenPos(origin);
        ImGui.Dummy(new float2(width, size.Y + 4f * ImGuiHelper.InterfaceScale));
        return clicked;
    }

    /// <summary>The same stages one under another over the width of the page, with their status at the right.</summary>
    /// <returns>The stage clicked this frame, or -1.</returns>
    public static int DrawList(string id, ReadOnlySpan<Stage> stages)
    {
        float scale = ImGuiHelper.InterfaceScale, pad = Pad, line = Line, width = ConsoleStyle.ContentAvailWidth();
        (float nameH, float smallH) = Fonts();
        float2 origin = ImGui.GetCursorScreenPos();
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        int clicked = -1;
        float y = 0f;
        for (int i = 0; i < stages.Length; i++)
        {
            Stage stage = stages[i];
            float height = stage.Minor ? pad * 1.2f + smallH : pad * 1.5f + nameH + (stage.Detail.Length > 0 ? line + smallH : 0f);
            float2 min = origin + new float2(0f, y), max = min + new float2(width, height);
            y += height;
            ImGui.SetCursorScreenPos(min);
            if (ImGui.InvisibleButton(id + "#" + i, new float2(width, height)))
                clicked = i;
            dl.PushClipRect(min, max, true);
            Box(dl, min, max, in stage, picked: false, ImGui.IsItemHovered());
            float top = min.Y + (stage.Tint != null ? pad * 0.75f : pad * 0.6f), right = max.X - pad;
            if (stage.Minor)
            {
                Small(dl, new float2(min.X + pad, top), Ink(in stage, picked: false), stage.Name);
                Small(dl, new float2(min.X + pad + ConsoleUi.SmallWidth(stage.Name) + pad, top), Palette.Dim.Solid, stage.Detail);
                Small(dl, new float2(right - ConsoleUi.SmallWidth(stage.Status), top), StatusInk(in stage), stage.Status);
            }
            else
            {
                Name(dl, new float2(min.X + pad, top), in stage, picked: false, nameH, smallH);
                Small(dl, new float2(right - ConsoleUi.SmallWidth(stage.Status), top + (nameH - smallH) * 0.5f), StatusInk(in stage), stage.Status);
                Small(dl, new float2(min.X + pad, top + nameH + line), Palette.Dim.Solid, stage.Detail);
            }
            dl.PopClipRect();
        }
        ImGui.SetCursorScreenPos(origin);
        ImGui.Dummy(new float2(width, y + 4f * scale));
        return clicked;
    }

    /// <summary>The size it takes with at most this width.</summary>
    public static float2 Measure(ReadOnlySpan<Stage> stages, float room)
    {
        (float nameH, float smallH) = Fonts();
        (_, float w, float h) = StageLayout.Place(Widths(stages, room), room, Height(stages, nameH, smallH), 2f * ImGuiHelper.InterfaceScale, centred: true);
        return new float2(w, h);
    }

    public static int DrawAt(string id, ReadOnlySpan<Stage> stages, int open, float2 origin, float room, bool centred, out float2 size)
    {
        float scale = ImGuiHelper.InterfaceScale, pad = Pad, line = Line;
        (float nameH, float smallH) = Fonts();
        float height = Height(stages, nameH, smallH);
        float[] widths = Widths(stages, room);
        ((float X, float Y)[] places, float across, float down) = StageLayout.Place(widths, room, height, 2f * scale, centred);
        size = new float2(across, down);
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        int clicked = -1;
        for (int i = 0; i < stages.Length; i++)
        {
            Stage stage = stages[i];
            float w = widths[i], nameW = stage.Minor ? ConsoleUi.SmallWidth(stage.Name) : ConsoleUi.LabelWidth(stage.Name);
            float2 min = origin + new float2(places[i].X, places[i].Y), max = min + new float2(w, height);
            ImGui.SetCursorScreenPos(min);
            if (ImGui.InvisibleButton(id + "#" + i, new float2(w, height)))
                clicked = i;
            bool hovered = ImGui.IsItemHovered(), picked = i == open;

            dl.PushClipRect(min, max, true);
            Box(dl, min, max, in stage, picked, hovered);
            float top = min.Y + pad * 0.6f;
            if (stage.Minor)
                Small(dl, new float2(min.X + (w - nameW) * 0.5f, top + (nameH - smallH) * 0.5f), Ink(in stage, picked), stage.Name);
            else
                Name(dl, new float2(min.X + pad, top), in stage, picked, nameH, smallH);
            top += nameH + line;
            float detailX = stage.Minor ? min.X + (w - ConsoleUi.SmallWidth(stage.Detail)) * 0.5f : min.X + pad;
            Small(dl, new float2(detailX, top), Palette.Dim.Solid, stage.Detail);
            float statusX = stage.Minor ? min.X + (w - ConsoleUi.SmallWidth(stage.Status)) * 0.5f : min.X + pad;
            Small(dl, new float2(statusX, top + smallH + line), StatusInk(in stage), stage.Status);
            dl.PopClipRect();
        }
        return clicked;
    }

    private static void Box(ImDrawListPtr dl, float2 min, float2 max, in Stage stage, bool picked, bool hovered)
    {
        float scale = ImGuiHelper.InterfaceScale;
        dl.AddRectFilled(min, max, picked ? new ImColor8(37, 56, 64, 255) : hovered ? new ImColor8(40, 45, 53, 255) : stage.Minor ? new ImColor8(18, 21, 26, 255) : new ImColor8(27, 31, 37, 255), 0f);
        dl.AddRect(min, max, hovered ? Palette.Dim.Solid : Palette.Grid.Solid, 0f, ImDrawFlags.None, 1f * scale);
        if (picked)
            dl.AddRectFilled(new float2(min.X, max.Y - 3f * scale), max, Palette.Afc.Solid, 0f);
        if (stage.Tint is { } tint)
            dl.AddRectFilled(min, new float2(max.X, min.Y + 3f * scale), tint.Solid, 0f);
    }

    private static void Name(ImDrawListPtr dl, float2 at, in Stage stage, bool picked, float nameH, float smallH)
    {
        ConsoleUi.PushRow();
        dl.AddText(at, Ink(in stage, picked), stage.Name);
        ConsoleStyle.PopFont();
        Small(dl, new float2(at.X + ConsoleUi.LabelWidth(stage.Name) + 6f * ImGuiHelper.InterfaceScale, at.Y + (nameH - smallH) * 0.5f), Palette.Target.Solid, stage.Mark);
    }

    private static ImColor8 Ink(in Stage stage, bool picked) => stage.Tint is { } own ? own.Solid : stage.Minor && !picked ? Palette.Dim.Solid : Palette.Text.Solid;

    private static ImColor8 StatusInk(in Stage stage) => (stage.Danger ? Palette.Bad : stage.Warn ? Palette.Warn : stage.Good ? Palette.Good : Palette.Dim).Solid;

    private static (float Name, float Small) Fonts()
    {
        ConsoleUi.PushRow();
        float name = ImGui.GetFontSize();
        ConsoleStyle.PopFont();
        ConsoleUi.PushSmall();
        float small = ImGui.GetFontSize();
        ConsoleStyle.PopFont();
        return (name, small);
    }

    private static float Height(ReadOnlySpan<Stage> stages, float nameH, float smallH)
    {
        bool detail = false, status = false;
        foreach (Stage stage in stages)
        {
            detail |= stage.Detail.Length > 0;
            status |= stage.Status.Length > 0;
        }
        return Pad * 1.5f + nameH + (detail ? smallH + Line : 0f) + (status ? smallH + Line : 0f);
    }

    // The same from frame to frame: a box gets the room for its longest texts, and not for those of now.
    private static float[] Widths(ReadOnlySpan<Stage> stages, float room)
    {
        var widths = new float[stages.Length];
        for (int i = 0; i < widths.Length; i++)
        {
            Stage stage = stages[i];
            PlannerText.StageRoom least = stage.Room ?? default;
            float wide = Math.Max(ConsoleUi.SmallWidth(stage.Mark), ConsoleUi.SmallWidth(least.Mark ?? "")), mark = wide > 0f ? wide + 6f * ImGuiHelper.InterfaceScale : 0f;
            float detail = Math.Max(ConsoleUi.SmallWidth(stage.Detail), ConsoleUi.SmallWidth(least.Detail ?? "")), status = Math.Max(ConsoleUi.SmallWidth(stage.Status), ConsoleUi.SmallWidth(least.Status ?? ""));
            float name = stage.Minor ? ConsoleUi.SmallWidth(stage.Name) : ConsoleUi.LabelWidth(stage.Name);
            widths[i] = Math.Min(room, Pad * 2f + Math.Max(name + mark, Math.Max(detail, status)));
        }
        return widths;
    }

    private static void Small(ImDrawListPtr dl, float2 at, ImColor8 ink, string text)
    {
        if (text.Length == 0)
            return;
        ConsoleUi.PushSmall();
        dl.AddText(at, ink, text);
        ConsoleStyle.PopFont();
    }
}

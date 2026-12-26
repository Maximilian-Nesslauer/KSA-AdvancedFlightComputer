using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Canvas;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>One button of a <see cref="StageMenu"/>.</summary>
/// <param name="Mark">A short word after the name, such as HOLD.</param>
/// <param name="Minor">A step between two stages, drawn smaller and dim.</param>
internal readonly record struct Stage(string Name, string Detail = "", string Status = "", string Mark = "", bool Good = false, bool Warn = false, bool Danger = false, bool Minor = false);

/// <summary>A menu of the stages of a plan: a row of joined buttons in order, one of them picked, wrapped onto more rows where the page is narrow.</summary>
internal static class StageMenu
{
    /// <returns>The stage clicked this frame, or -1.</returns>
    public static int Draw(string id, ReadOnlySpan<Stage> stages, int open)
    {
        if (stages.Length == 0)
            return -1;
        float scale = ImGuiHelper.InterfaceScale;
        float2 origin = ImGui.GetCursorScreenPos();
        float width = ConsoleStyle.ContentAvailWidth();
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        ConsoleUi.PushRow();
        float nameH = ImGui.GetFontSize();
        ConsoleStyle.PopFont();
        ConsoleUi.PushSmall();
        float smallH = ImGui.GetFontSize();
        ConsoleStyle.PopFont();
        float pad = 8f * scale, line = 3f * scale;
        bool detail = false, status = false;
        foreach (Stage stage in stages)
        {
            detail |= stage.Detail.Length > 0;
            status |= stage.Status.Length > 0;
        }
        float height = pad * 1.5f + nameH + (detail ? smallH + line : 0f) + (status ? smallH + line : 0f);

        int clicked = -1;
        float x = 0f, y = 0f;
        for (int i = 0; i < stages.Length; i++)
        {
            Stage stage = stages[i];
            float markW = stage.Mark.Length > 0 ? ConsoleUi.SmallWidth(stage.Mark) + 6f * scale : 0f;
            float nameW = stage.Minor ? ConsoleUi.SmallWidth(stage.Name) : ConsoleUi.LabelWidth(stage.Name);
            float w = Math.Min(width, pad * 2f + Math.Max(nameW + markW, Math.Max(ConsoleUi.SmallWidth(stage.Detail), ConsoleUi.SmallWidth(stage.Status))));
            if (x > 0f && x + w > width)
            {
                x = 0f;
                y += height + 2f * scale;
            }
            float2 min = origin + new float2(x, y), max = min + new float2(w, height);
            ImGui.SetCursorScreenPos(min);
            if (ImGui.InvisibleButton(id + "#" + i, new float2(w, height)))
                clicked = i;
            bool hovered = ImGui.IsItemHovered(), picked = i == open;

            dl.PushClipRect(min, max, true);
            dl.AddRectFilled(min, max, picked ? new ImColor8(37, 56, 64, 255) : hovered ? new ImColor8(40, 45, 53, 255) : stage.Minor ? new ImColor8(18, 21, 26, 255) : new ImColor8(27, 31, 37, 255), 0f);
            dl.AddRect(min, max, hovered ? Palette.Dim.Solid : Palette.Grid.Solid, 0f, ImDrawFlags.None, 1f * scale);
            if (picked)
                dl.AddRectFilled(new float2(min.X, max.Y - 3f * scale), max, Palette.Afc.Solid, 0f);
            ImColor8 ink = stage.Minor && !picked ? Palette.Dim.Solid : Palette.Text.Solid;
            float top = min.Y + pad * 0.6f;
            if (stage.Minor)
            {
                Small(dl, new float2(min.X + (w - nameW) * 0.5f, top + (nameH - smallH) * 0.5f), ink, stage.Name);
            }
            else
            {
                ConsoleUi.PushRow();
                dl.AddText(new float2(min.X + pad, top), ink, stage.Name);
                ConsoleStyle.PopFont();
                Small(dl, new float2(min.X + pad + nameW + 6f * scale, top + (nameH - smallH) * 0.5f), Palette.Target.Solid, stage.Mark);
            }
            top += nameH + line;
            float detailX = stage.Minor ? min.X + (w - ConsoleUi.SmallWidth(stage.Detail)) * 0.5f : min.X + pad;
            Small(dl, new float2(detailX, top), Palette.Dim.Solid, stage.Detail);
            ImColor8 tone = stage.Danger ? Palette.Bad.Solid : stage.Warn ? Palette.Warn.Solid : stage.Good ? Palette.Good.Solid : Palette.Dim.Solid;
            Small(dl, new float2(min.X + pad, top + smallH + line), tone, stage.Status);
            dl.PopClipRect();
            x += w;
        }
        ImGui.SetCursorScreenPos(origin);
        ImGui.Dummy(new float2(width, y + height + 4f * scale));
        return clicked;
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

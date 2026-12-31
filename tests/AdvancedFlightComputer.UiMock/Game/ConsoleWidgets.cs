using System.Numerics;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using N = ImGuiNET;
using V = KSA.ConsoleStyleValues;

namespace KSA;

public interface IComboable
{
    string GetName();
    string GetKey();
}

public static class ConsoleWidgets
{
    private static float Scale => ImGuiHelper.InterfaceScale;
    private static float _rowWidth;

    public static float ButtonHeight => MathF.Round(V.ButtonHeight * Scale);
    public static float MinRowGapPx => V.MinRowGap * Scale;
    public static float MinControlGapPx => V.MinControlGap * Scale;
    public static float RowLabelInsetPx => V.RowLabelInset * Scale;
    public static float RegionHeaderRuleGapPx => V.RegionHeaderRuleGap * Scale;
    public static float ReadoutColumnGapPx => V.ReadoutColumnGap * Scale;
    public static float ComboTextPaddingPx => V.ComboTextPadding * Scale;
    public static float CheckboxStateGapPx => V.CheckboxStateGap * Scale;
    public static float TooltipRoundingPx => V.TooltipRounding * Scale;

    #region Rows

    /// <summary>The corner of the row that began last.</summary>
    public static float2 RowMin { get; private set; }
    public static float RowControlWidth => MathF.Round(_rowWidth * V.RowControlShare);
    public static bool RowHovered => N.ImGui.IsWindowHovered(N.ImGuiHoveredFlags.ChildWindows) && N.ImGui.IsMouseHoveringRect(RowMin, RowMin + new float2(_rowWidth, ConsoleStyle.FrameHeightPx));

    /// <summary>Draws the label and puts the cursor at the control.</summary>
    public static void BeginRow(ReadOnlySpan<char> label)
    {
        _rowWidth = ConsoleStyle.ContentAvailWidth();
        RowMin = N.ImGui.GetCursorScreenPos();
        ConsoleStyle.PushLabelFont();
        ImGui.GetWindowDrawList().AddText(RowMin + new float2(RowLabelInsetPx, 0.5f * (ConsoleStyle.FrameHeightPx - N.ImGui.GetFontSize())), ConsoleStyle.ApplyAlpha(ConsoleStyle.TextLabelU32), label);
        ConsoleStyle.PopFont();
        N.ImGui.SetCursorScreenPos(new float2(RowMin.X + _rowWidth - RowControlWidth, RowMin.Y));
        ConsoleStyle.PushValueFont();
    }

    public static void EndRow() => ConsoleStyle.PopFont();

    #endregion

    #region Buttons

    public static float ButtonWidth(ReadOnlySpan<char> label)
    {
        ConsoleStyle.PushLabelFont();
        float w = N.ImGui.CalcTextSize(label.ToString()).X + 2f * V.ButtonPadding * Scale;
        ConsoleStyle.PopFont();
        return MathF.Ceiling(w);
    }

    public static bool Button(ReadOnlySpan<char> label, ReadOnlySpan<char> id, float2 size) => Button(label, id, size, ConsoleStyle.PanelRaisedU32, ConsoleStyle.FrameU32, ConsoleStyle.TextPrimaryU32);
    public static bool DangerButton(ReadOnlySpan<char> label, ReadOnlySpan<char> id, float2 size) => Button(label, id, size, ConsoleStyle.PanelRaisedU32, ConsoleStyle.DangerU32, ConsoleStyle.DangerU32);
    /// <summary>The lit verb of a footer.</summary>
    public static bool PrimaryButton(ReadOnlySpan<char> label, ReadOnlySpan<char> id, float2 size) => Button(label, id, size, ConsoleStyle.PendingU32, ConsoleStyle.PendingU32, N.ImGui.ColorConvertFloat4ToU32(ConsoleStyle.PendingText));

    private static bool Button(ReadOnlySpan<char> label, ReadOnlySpan<char> id, float2 size, uint fill, uint edge, uint ink)
    {
        size = new float2(size.X > 0f ? size.X : ButtonWidth(label), size.Y > 0f ? size.Y : ConsoleStyle.FrameHeightPx);
        float2 at = N.ImGui.GetCursorScreenPos();
        bool hit = N.ImGui.InvisibleButton(id.ToString(), size);
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        dl.AddRectFilled(at, at + size, ConsoleStyle.ApplyAlpha(fill), ConsoleStyle.FrameRoundingPx);
        if (N.ImGui.IsItemHovered())
            dl.AddRectFilled(at, at + size, ConsoleStyle.ApplyAlpha(ConsoleStyle.ButtonHoverLightenU32), ConsoleStyle.FrameRoundingPx);
        dl.AddRect(at, at + size, ConsoleStyle.ApplyAlpha(edge), ConsoleStyle.FrameRoundingPx, ImDrawFlags.None, ConsoleStyle.WindowBorderThicknessPx);
        ConsoleStyle.PushLabelFont();
        float2 text = N.ImGui.CalcTextSize(label.ToString());
        dl.AddText(new float2(MathF.Round(at.X + 0.5f * (size.X - text.X)), MathF.Round(at.Y + 0.5f * (size.Y - text.Y))), ConsoleStyle.ApplyAlpha(ink), label);
        ConsoleStyle.PopFont();
        return hit;
    }

    #endregion

    #region Inputs

    /// <summary>The dark ground of an input or a picture.</summary>
    public static void InputWell(float2 min, float2 size)
    {
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        dl.AddRectFilled(min, min + size, ConsoleStyle.ApplyAlpha(ConsoleStyle.InsetU32), ConsoleStyle.FrameRoundingPx);
        dl.AddRect(min, min + size, ConsoleStyle.ApplyAlpha(ConsoleStyle.FrameU32), ConsoleStyle.FrameRoundingPx, ImDrawFlags.None, ConsoleStyle.WindowBorderThicknessPx);
    }

    /// <summary>A combo as wide as the control of a row. While it returns true, end it with <see cref="EndComboControl"/>.</summary>
    public static bool BeginComboControl(ReadOnlySpan<char> id, ReadOnlySpan<char> shown, bool pending)
    {
        float2 at = N.ImGui.GetCursorScreenPos(), size = new(RowControlWidth, ConsoleStyle.FrameHeightPx);
        string popup = id.ToString() + "Popup";
        if (N.ImGui.InvisibleButton(id.ToString(), size))
            N.ImGui.OpenPopup(popup);
        InputWell(at, size);
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        float arrow = V.ComboArrow * Scale, pad = ComboTextPaddingPx, r = 4f * Scale;
        dl.PushClipRect(at, at + new float2(size.X - arrow, size.Y), true);
        dl.AddText(at + new float2(pad, 0.5f * (size.Y - N.ImGui.GetFontSize())), ConsoleStyle.ApplyAlpha(ConsoleStyle.TextPrimaryU32), shown);
        dl.PopClipRect();
        var tip = new float2(at.X + size.X - 0.5f * arrow, at.Y + 0.5f * size.Y + 0.8f * r);
        dl.AddTriangleFilled(tip, tip + new float2(-r, -1.6f * r), tip + new float2(r, -1.6f * r), ConsoleStyle.ApplyAlpha(N.ImGui.IsItemHovered() ? ConsoleStyle.TextPrimaryU32 : ConsoleStyle.TextLabelU32));
        N.ImGui.SetNextWindowPos(at + new float2(0f, size.Y));
        N.ImGui.SetNextWindowSizeConstraints(new Vector2(size.X, 0f), new Vector2(size.X, 12f * ConsoleStyle.FrameHeightPx));
        return N.ImGui.BeginPopup(popup);
    }

    public static void EndComboControl() => N.ImGui.EndPopup();

    /// <summary>A switch.</summary>
    public static bool Checkbox(ReadOnlySpan<char> id, ref bool value, bool pending)
    {
        float2 at = N.ImGui.GetCursorScreenPos(), box = new(V.CheckboxWidth * Scale, V.CheckboxHeight * Scale);
        bool hit = N.ImGui.InvisibleButton(id.ToString(), new float2(box.X, ConsoleStyle.FrameHeightPx));
        if (hit)
            value = !value;
        at += new float2(0f, MathF.Round(0.5f * (ConsoleStyle.FrameHeightPx - box.Y)));
        InputWell(at, box);
        float inset = 2f * Scale, knob = 0.45f * box.X, x = value ? at.X + box.X - inset - knob : at.X + inset;
        ImGui.GetWindowDrawList().AddRectFilled(new float2(x, at.Y + inset), new float2(x + knob, at.Y + box.Y - inset), ConsoleStyle.ApplyAlpha(value ? ConsoleStyle.TextPrimaryU32 : ConsoleStyle.TextMutedU32), 2f * Scale);
        return hit;
    }

    public static bool TextLine(ReadOnlySpan<char> id, ref string text, bool pending, out bool editing)
    {
        N.ImGui.SetNextItemWidth(RowControlWidth);
        bool done = N.ImGui.InputText("##" + id.ToString(), ref text, 256, N.ImGuiInputTextFlags.EnterReturnsTrue);
        editing = N.ImGui.IsItemActive();
        return done;
    }

    #endregion

    #region Cards

    /// <summary>While it returns true, end it with <see cref="EndTooltipCard"/>.</summary>
    public static bool BeginTooltipCard(ReadOnlySpan<char> title, float leastWidth)
    {
        N.ImGui.SetNextWindowSizeConstraints(new Vector2(leastWidth, 0f), new Vector2(float.MaxValue));
        if (!N.ImGui.BeginTooltip())
            return false;
        ConsoleStyle.PushLabelFont();
        N.ImGui.Text(title.ToString());
        ConsoleStyle.PopFont();
        N.ImGui.Separator();
        return true;
    }

    public static void EndTooltipCard() => N.ImGui.EndTooltip();

    #endregion
}

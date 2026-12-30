using System.Numerics;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using N = ImGuiNET;
using V = KSA.ConsoleStyleValues;

// Stand-ins for the console look of KSA. The members are those of the game, the drawing is a guess, and the numbers are in ConsoleStyleValues.
namespace KSA;

public static class ImGuiHelper
{
    /// <summary>The interface scale of the game settings.</summary>
    public static float InterfaceScale = 1f;

    public static void DrawTooltip(string text) => N.ImGui.SetTooltip(text);
    /// <summary>Behind every window, over the scene.</summary>
    public static ImDrawListPtr GetMainOverlayDrawList() => new(N.ImGui.GetBackgroundDrawList());
}

public struct ConsoleLayout
{
    public float2 WindowPos, WindowSize, TitlebarPos, TitlebarSize, BodyPos, BodySize, FooterPos, FooterSize;
}

public static class ConsoleStyle
{
    private static float Scale => ImGuiHelper.InterfaceScale;

    #region Colours

    private static float4 Of((uint Rgb, float Alpha) c) => new((c.Rgb >> 16 & 255) / 255f, (c.Rgb >> 8 & 255) / 255f, (c.Rgb & 255) / 255f, c.Alpha);
    private static uint U32(in float4 c) => N.ImGui.ColorConvertFloat4ToU32(c);

    public static readonly float4 TextPrimary = Of(V.TextPrimary), TextLabel = Of(V.TextLabel), TextMuted = Of(V.TextMuted), Pending = Of(V.Pending), PendingText = Of(V.PendingText), Danger = Of(V.Danger), Positive = Of(V.Positive),
        Panel = Of(V.Panel), PanelRaised = Of(V.PanelRaised), Inset = Of(V.Inset), Frame = Of(V.Frame), Hairline = Of(V.Hairline), ActiveTool = Of(V.ActiveTool), RowHoverWash = Of(V.RowHoverWash), TopHighlight = Of(V.TopHighlight),
        ButtonHoverLighten = Of(V.ButtonHoverLighten), Transparent = default;

    public static uint TextPrimaryU32 => U32(TextPrimary);
    public static uint TextLabelU32 => U32(TextLabel);
    public static uint TextMutedU32 => U32(TextMuted);
    public static uint PendingU32 => U32(Pending);
    public static uint DangerU32 => U32(Danger);
    public static uint PositiveU32 => U32(Positive);
    public static uint PanelU32 => U32(Panel);
    public static uint PanelRaisedU32 => U32(PanelRaised);
    public static uint InsetU32 => U32(Inset);
    public static uint FrameU32 => U32(Frame);
    public static uint HairlineU32 => U32(Hairline);
    public static uint ActiveToolU32 => U32(ActiveTool);
    public static uint RowHoverWashU32 => U32(RowHoverWash);
    public static uint TopHighlightU32 => U32(TopHighlight);
    public static uint ButtonHoverLightenU32 => U32(ButtonHoverLighten);

    public static uint ApplyAlpha(uint color) => ApplyAlpha(color, N.ImGui.GetStyle().Alpha);
    public static uint ApplyAlpha(uint color, float alpha) => color & 0xFFFFFF | (uint)((color >> 24) * Math.Clamp(alpha, 0f, 1f)) << 24;

    #endregion

    #region Sizes

    public static float FrameHeightPx => MathF.Round(V.FrameHeight * Scale);
    public static float FrameRoundingPx => V.FrameRounding * Scale;
    public static float WindowBorderThicknessPx => MathF.Max(1f, V.WindowBorder * Scale);
    public static float BezelInsetPx => MathF.Max(1f, V.BezelInset * Scale);
    public static float ModifiedTickThicknessPx => V.ModifiedTick * Scale;
    public static float ContentPaddingPx => V.ContentPadding * Scale;
    public static float2 ScaledWindowPaddingPx => new(V.WindowPaddingX * Scale, V.WindowPaddingY * Scale);
    public static float TitlebarHorizontalPaddingPx => V.TitlebarPadding * Scale;
    public static float TitlebarContextTagGapPx => V.TitlebarGap * Scale;
    public static float TitlebarSignatureGapPx => V.TitlebarGap * Scale;
    public static float CloseButtonSizePx => V.CloseButton * Scale;
    public static float FooterHeight => V.FooterHeight * Scale;
    public static float FooterHorizontalPaddingPx => V.FooterPadding * Scale;
    public static float ScrollbarGutterPx => V.ScrollbarGutter * Scale;

    public static float ContentAvailWidth() => N.ImGui.GetContentRegionAvail().X;

    #endregion

    #region Fonts

    public static void EnsureInitialized() { }
    public static void PushLabelFont(float share = 1f) => N.ImGui.PushFont(AdvancedFlightComputer.UiMock.Fonts.At(V.LabelFont * share * Scale));
    public static void PushValueFont(float share = 1f) => N.ImGui.PushFont(AdvancedFlightComputer.UiMock.Fonts.At(V.ValueFont * share * Scale));
    public static void PushSignatureFont(float share = 1f) => N.ImGui.PushFont(AdvancedFlightComputer.UiMock.Fonts.At(V.SignatureFont * share * Scale));
    public static void PopFont() => N.ImGui.PopFont();

    #endregion

    #region Window

    public static ConsoleLayout CurrentLayout { get; private set; }

    /// <summary>The style that the game keeps between frames.</summary>
    internal static void Apply()
    {
        N.ImGuiStylePtr s = N.ImGui.GetStyle();
        s.WindowPadding = ScaledWindowPaddingPx;
        s.WindowRounding = V.WindowRounding * Scale;
        s.WindowBorderSize = WindowBorderThicknessPx;
        s.FrameRounding = FrameRoundingPx;
        s.FrameBorderSize = WindowBorderThicknessPx;
        s.PopupRounding = V.TooltipRounding * Scale;
        s.ScrollbarSize = V.ScrollbarSize * Scale;
        s.ItemSpacing = new Vector2(V.ItemSpacingX, V.ItemSpacingY) * Scale;
        s.ItemInnerSpacing = new Vector2(V.ItemInnerSpacing) * Scale;
        s.FramePadding = new Vector2(V.FramePaddingX, 0.5f * (V.FrameHeight - V.ValueFont)) * Scale;
        void Color(N.ImGuiCol which, in float4 color) => s.Colors[(int)which] = color;
        Color(N.ImGuiCol.Text, TextPrimary);
        Color(N.ImGuiCol.TextDisabled, TextMuted);
        Color(N.ImGuiCol.WindowBg, Panel);
        Color(N.ImGuiCol.ChildBg, Transparent);
        Color(N.ImGuiCol.PopupBg, PanelRaised);
        Color(N.ImGuiCol.Border, Frame);
        Color(N.ImGuiCol.FrameBg, Inset);
        Color(N.ImGuiCol.FrameBgHovered, Inset);
        Color(N.ImGuiCol.FrameBgActive, Inset);
        Color(N.ImGuiCol.Button, PanelRaised);
        Color(N.ImGuiCol.ButtonHovered, Frame);
        Color(N.ImGuiCol.ButtonActive, ActiveTool);
        Color(N.ImGuiCol.Header, ActiveTool);
        Color(N.ImGuiCol.HeaderHovered, Frame);
        Color(N.ImGuiCol.HeaderActive, ActiveTool);
        Color(N.ImGuiCol.ScrollbarBg, Transparent);
        Color(N.ImGuiCol.ScrollbarGrab, Frame);
        Color(N.ImGuiCol.Separator, Hairline);
    }

    /// <summary>A window with the title strip, room for a footer, and the cursor at the body.</summary>
    public static bool BeginWindow(ReadOnlySpan<char> id, ReadOnlySpan<char> title, ReadOnlySpan<char> signature, ref bool open, float2 size, ImGuiWindowFlags flags = 0, ImGuiCond cond = ImGuiCond.Always, bool pinToMainViewport = true)
    {
        N.ImGui.SetNextWindowSize(size, (N.ImGuiCond)cond);
        N.ImGui.PushStyleVar(N.ImGuiStyleVar.WindowPadding, Vector2.Zero);
        bool shown = N.ImGui.Begin(title.ToString() + "###" + id.ToString(), (N.ImGuiWindowFlags)flags | N.ImGuiWindowFlags.NoTitleBar | N.ImGuiWindowFlags.NoCollapse);
        N.ImGui.PopStyleVar();
        if (!shown)
        {
            N.ImGui.End();
            return false;
        }
        float2 at = N.ImGui.GetWindowPos(), whole = N.ImGui.GetWindowSize();
        float top = V.TitlebarHeight * Scale, foot = FooterHeight;
        CurrentLayout = new ConsoleLayout
        {
            WindowPos = at, WindowSize = whole, TitlebarPos = at, TitlebarSize = new float2(whole.X, top), BodyPos = at + new float2(0f, top), BodySize = new float2(whole.X, whole.Y - top - foot),
            FooterPos = at + new float2(0f, whole.Y - foot), FooterSize = new float2(whole.X, foot),
        };
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        float border = WindowBorderThicknessPx, x = at.X + TitlebarHorizontalPaddingPx, middle = at.Y + 0.5f * top;
        dl.AddRectFilled(at + new float2(border, border), at + new float2(whole.X - border, top), PanelRaisedU32, V.WindowRounding * Scale, ImDrawFlags.RoundCornersTop);
        dl.AddLine(at + new float2(0f, top), at + new float2(whole.X, top), HairlineU32, border);
        PushSignatureFont();
        dl.AddText(new float2(x, middle - 0.5f * N.ImGui.GetFontSize()), TextMutedU32, signature);
        x += N.ImGui.CalcTextSize(signature.ToString()).X + TitlebarSignatureGapPx;
        PopFont();
        PushLabelFont();
        dl.AddText(new float2(x, middle - 0.5f * N.ImGui.GetFontSize()), TextPrimaryU32, title);
        PopFont();
        CloseButton(dl, new float2(at.X + whole.X - TitlebarHorizontalPaddingPx - CloseButtonSizePx, middle - 0.5f * CloseButtonSizePx), ref open);
        N.ImGui.SetCursorScreenPos(CurrentLayout.BodyPos);
        return true;
    }

    private static void CloseButton(ImDrawListPtr dl, float2 at, ref bool open)
    {
        float box = CloseButtonSizePx;
        N.ImGui.SetCursorScreenPos(at);
        if (N.ImGui.InvisibleButton("##close", new Vector2(box)))
            open = false;
        uint ink = N.ImGui.IsItemHovered() ? TextPrimaryU32 : TextMutedU32;
        dl.AddRect(at, at + new float2(box, box), FrameU32, FrameRoundingPx, ImDrawFlags.None, WindowBorderThicknessPx);
        float2 a = at + new float2(0.32f * box, 0.32f * box), b = at + new float2(0.68f * box, 0.68f * box);
        dl.AddLine(a, b, ink, WindowBorderThicknessPx);
        dl.AddLine(new float2(b.X, a.Y), new float2(a.X, b.Y), ink, WindowBorderThicknessPx);
    }

    public static void EndWindow() => N.ImGui.End();

    /// <summary>A region of the window that can scroll.</summary>
    public static void BeginBody(ReadOnlySpan<char> id, float2 at, float2 size, ImGuiWindowFlags flags = 0)
    {
        N.ImGui.SetCursorScreenPos(at);
        N.ImGui.PushStyleVar(N.ImGuiStyleVar.WindowPadding, Vector2.Zero);
        N.ImGui.BeginChild(id.ToString(), size, N.ImGuiChildFlags.None, (N.ImGuiWindowFlags)flags);
        N.ImGui.PopStyleVar();
    }

    public static void EndBody() => N.ImGui.EndChild();

    public static void PushWidgetStyle() => PushValueFont();
    public static void PopWidgetStyle() => PopFont();

    #endregion

    #region Footer

    public static void BeginFooter()
    {
        ConsoleLayout l = CurrentLayout;
        float border = WindowBorderThicknessPx;
        ImDrawListPtr dl = ImGui.GetWindowDrawList();
        dl.AddRectFilled(l.FooterPos + new float2(border, 0f), l.FooterPos + l.FooterSize - new float2(border, border), PanelRaisedU32, V.WindowRounding * Scale, ImDrawFlags.RoundCornersBottom);
        dl.AddLine(l.FooterPos, l.FooterPos + new float2(l.FooterSize.X, 0f), HairlineU32, border);
        PushValueFont();
        N.ImGui.SetCursorScreenPos(l.FooterPos + new float2(FooterHorizontalPaddingPx, 0.5f * (l.FooterSize.Y - ConsoleWidgets.ButtonHeight)));
    }

    public static void EndFooter() => PopFont();

    /// <summary>Puts the cursor where a row of buttons of this width ends at the right edge.</summary>
    public static void FooterRightAlign(float width)
    {
        ConsoleLayout l = CurrentLayout;
        N.ImGui.SetCursorScreenPos(new float2(l.FooterPos.X + l.FooterSize.X - FooterHorizontalPaddingPx - width, l.FooterPos.Y + 0.5f * (l.FooterSize.Y - ConsoleWidgets.ButtonHeight)));
    }

    public static void FooterStatus(ReadOnlySpan<char> format, bool pending) => FooterText(format, pending ? Pending : TextPrimary, pending);
    public static void FooterWarning(ReadOnlySpan<char> format) => FooterText(format, Danger, false);

    private static void FooterText(ReadOnlySpan<char> format, in float4 ink, bool dot)
    {
        ConsoleLayout l = CurrentLayout;
        float size = N.ImGui.GetFontSize(), x = l.FooterPos.X + FooterHorizontalPaddingPx, middle = l.FooterPos.Y + 0.5f * l.FooterSize.Y;
        if (dot)
        {
            ImGui.GetWindowDrawList().AddCircleFilled(new float2(x + 0.15f * size, middle), 0.15f * size, U32(ink));
            x += 0.6f * size;
        }
        N.ImGui.SetCursorScreenPos(new float2(x, middle - 0.5f * size));
        N.ImGui.TextColored(ink, format.ToString());
    }

    #endregion
}

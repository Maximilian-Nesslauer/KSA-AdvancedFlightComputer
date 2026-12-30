namespace KSA;

/// <summary>
/// GUESSED. The colours and sizes of ConsoleStyle and ConsoleWidgets, which are in KSA.dll. These are measured in the screenshots of docs/images/console (build 2026.10.25.5707, scaled JPEGs), so a colour is off
/// by a few steps and a size by a pixel or two. This is the only file with such values. README.md says how to replace them.
/// </summary>
internal static class ConsoleStyleValues
{
    #region Colours, 0xRRGGBB and alpha

    public static readonly (uint Rgb, float Alpha)
        TextPrimary = (0xE9EAEC, 1f),
        TextLabel = (0xB9BABE, 1f),
        TextMuted = (0x7C7D82, 1f),
        /// <summary>The gold of a lit verb.</summary>
        Pending = (0xF0C04A, 1f),
        PendingText = (0x1A1508, 1f),
        Danger = (0xE5534B, 1f),
        Positive = (0x6CC070, 1f),
        /// <summary>The body of a window.</summary>
        Panel = (0x121315, 1f),
        /// <summary>The title, the footer and the buttons.</summary>
        PanelRaised = (0x1F2025, 1f),
        /// <summary>The wells of the inputs.</summary>
        Inset = (0x0A0B0E, 1f),
        Frame = (0x36373B, 1f),
        Hairline = (0x2B2C30, 1f),
        ActiveTool = (0x28353D, 1f),
        RowHoverWash = (0xFFFFFF, 0.05f),
        TopHighlight = (0xFFFFFF, 0.06f),
        ButtonHoverLighten = (0xFFFFFF, 0.08f);

    #endregion

    #region Sizes, px at interface scale 1

    /// <summary>The height of a line of text as ImGui counts it. The advance of a letter is 0.6 / 1.32 of it, as in JetBrains Mono, the font the screenshots seem to have.</summary>
    public const float LabelFont = 20f, ValueFont = 20f, SignatureFont = 16f;

    public const float
        FrameHeight = 26f,
        FrameRounding = 3f,
        ButtonHeight = 28f,
        ButtonPadding = 10f,
        WindowBorder = 1f,
        WindowRounding = 4f,
        BezelInset = 1f,
        ModifiedTick = 3f,
        ContentPadding = 10f,
        TitlebarHeight = 40f,
        TitlebarPadding = 9f,
        TitlebarGap = 8f,
        CloseButton = 18f,
        FooterHeight = 46f,
        FooterPadding = 9f,
        ScrollbarSize = 10f,
        ScrollbarGutter = 4f,
        ItemSpacingX = 6f,
        ItemSpacingY = 4f,
        ItemInnerSpacing = 4f,
        FramePaddingX = 6f,
        WindowPaddingX = 10f,
        WindowPaddingY = 8f;

    /// <summary>The share of a row that its control takes, from the right.</summary>
    public const float RowControlShare = 0.57f;

    public const float
        MinRowGap = 2f,
        MinControlGap = 8f,
        RowLabelInset = 0f,
        RegionHeaderRuleGap = 8f,
        ReadoutColumnGap = 8f,
        ComboTextPadding = 7f,
        ComboArrow = 22f,
        CheckboxWidth = 28f,
        CheckboxHeight = 14f,
        CheckboxStateGap = 8f,
        TooltipRounding = 4f;

    #endregion
}

using System.Runtime.InteropServices;
using ImGuiNET;

namespace AdvancedFlightComputer.UiMock;

/// <summary>One monospaced font in every size the page asks for, because ImGui.NET has a picture of each letter for each size.</summary>
internal static unsafe class Fonts
{
    /// <summary>The width of a letter against the size of the font, as in JetBrains Mono. Another font is made as wide as that, so that rows break at the same places.</summary>
    private const float Advance = 0.6f / 1.32f;
    private const int Least = 8;

    private static readonly string[] Places =
    {
        // Windows
        @"%LOCALAPPDATA%\Microsoft\Windows\Fonts\JetBrainsMono-Regular.ttf", @"%WINDIR%\Fonts\JetBrainsMono-Regular.ttf", @"%WINDIR%\Fonts\CascadiaMono.ttf", @"%WINDIR%\Fonts\consola.ttf",
        // Linux
        "/usr/share/fonts/truetype/jetbrains-mono/JetBrainsMono-Regular.ttf", "/usr/share/fonts/TTF/JetBrainsMono-Regular.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
        // macOS
        "/Library/Fonts/JetBrainsMono-Regular.ttf", "/System/Library/Fonts/Menlo.ttc",
    };

    // ImGui reads the ranges when it builds the letters, so they stay where they are.
    private static readonly ushort[] Ranges = GC.AllocateArray<ushort>(13, pinned: true);
    private static readonly List<ImFontPtr> _sizes = new();

    public static string Name { get; private set; } = "";

    /// <param name="scale">The largest interface scale that will be used.</param>
    public static void Load(float scale)
    {
        new ushort[] { 0x20, 0xFF, 0x370, 0x3FF, 0x2010, 0x2030, 0x2190, 0x21FF, 0x2200, 0x22FF, 0x25A0, 0x25FF, 0 }.CopyTo(Ranges, 0);
        ImFontAtlasPtr atlas = ImGui.GetIO().Fonts;
        string? file = new[] { Environment.GetEnvironmentVariable("AFC_MOCK_FONT") ?? "" }.Concat(Places).Select(Environment.ExpandEnvironmentVariables).FirstOrDefault(File.Exists);
        Name = file ?? "the font of ImGui";
        float fit = 1f;
        if (file != null)
        {
            ImFontPtr probe = atlas.AddFontFromFileTTF(file, 100f);
            atlas.Build();
            fit = Advance / (probe.GetCharAdvance('M') / 100f);
            atlas.Clear();
        }
        _sizes.Clear();
        for (int px = Least; px <= 28f * scale; px++)
            _sizes.Add(file != null ? atlas.AddFontFromFileTTF(file, px * fit, null, Marshal.UnsafeAddrOfPinnedArrayElement(Ranges, 0)) : Stock(atlas, px));
        atlas.Build();
    }

    private static ImFontPtr Stock(ImFontAtlasPtr atlas, int px)
    {
        ImFontConfigPtr config = ImGuiNative.ImFontConfig_ImFontConfig();
        config.SizePixels = px;
        ImFontPtr font = atlas.AddFontDefault(config);
        config.Destroy();
        return font;
    }

    public static ImFontPtr At(float px) => _sizes[Math.Clamp((int)MathF.Round(px) - Least, 0, _sizes.Count - 1)];
}

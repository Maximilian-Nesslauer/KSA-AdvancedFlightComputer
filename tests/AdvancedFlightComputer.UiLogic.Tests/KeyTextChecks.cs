using AdvancedFlightComputer.Features.Ui.Logic;

internal static partial class Program
{
    private static void KeyTextRules()
    {
        string[] taken =
        {
            "Alt+M", "ALT + M", "alt m", "Left Alt+M", "LAlt+M", "L-Alt+M", "RightAlt+M", "AltGr+M", "AltLeft+M", "ModAlt+M", "LeftMenu+M", "LMENU+M", "VK_LMENU + VK_M", "<Alt>M", "[Alt][M]", "Alt:M", "(Alt) M", "Left Alt & M",
            "M+Alt", "KEY_M + ALT", "Alt+KeyM", "Alt+M (Map)", "Option+M", "\u2325M", "\u2387 M", "AltM", "N, Alt+M", "Alt+M / F4", "Ctrl+Alt+M", "Alt+Shift+M",
        };
        foreach (string text in taken)
            Check("Alt+M is taken: " + text, KeyText.HasWithAlt(text, "M") && KeyText.HasKey(text, "M"));
        foreach (string text in new[] { "M", "m", "KeyM", "KEY_M", "Shift+M", "Ctrl+M", "N, M" })
            Check("M without Alt leaves Alt+M free, and is listed: " + text, !KeyText.HasWithAlt(text, "M") && KeyText.HasKey(text, "M"));
        foreach (string? text in new[] { null, "", " ", "F4", "Alt", "LMENU", "Alt+N", "Alt+Comma", "Alt+Mouse1", "Alt+MMB", "Alt+Num", "NUM", "Alt+Minus", "ALT+F1", "Unassigned" })
            Check("no M: " + (text ?? "null"), !KeyText.HasWithAlt(text, "M") && !KeyText.HasKey(text, "M"));
        Check("the map button names the shortcut only while it works", PlannerText.OpenMapCard("Alt+M") == PlannerText.OpenMapTip + " Alt+M opens and closes it." && PlannerText.OpenMapCard("") == PlannerText.OpenMapTip);
    }
}

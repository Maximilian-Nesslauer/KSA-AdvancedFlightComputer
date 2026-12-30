using System;
using System.Collections.Generic;
using System.Text;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>Reads the text the game shows for a key binding. The game decides its format, so a text in doubt counts as the key.</summary>
internal static class KeyText
{
    /// <summary>Whether the text names both the key and Alt, in any order and with whatever else. Other modifiers and a second binding in the text do not clear it.</summary>
    public static bool HasWithAlt(string? binding, string key) => HasKey(binding, key) && HasAlt(binding);

    /// <summary>Whether the text has the key as a word of its own, also behind KEY or an Alt word without a gap.</summary>
    public static bool HasKey(string? binding, string key)
    {
        string name = key.ToUpperInvariant();
        foreach (string word in Words(binding))
        {
            if (!word.EndsWith(name, StringComparison.Ordinal))
                continue;
            string before = word.Substring(0, word.Length - name.Length);
            if (before is "" or "KEY" || IsAlt(before))
                return true;
        }
        return false;
    }

    private static bool HasAlt(string? binding)
    {
        // The two signs that keyboards print for Alt.
        if (binding != null && binding.IndexOfAny(new[] { '\u2325', '\u2387' }) >= 0)
            return true;
        foreach (string word in Words(binding))
        {
            if (IsAlt(word))
                return true;
        }
        return false;
    }

    // MENU is the Windows name of Alt, OPTION the one of the Mac.
    private static bool IsAlt(string word)
        => word.Contains("ALT", StringComparison.Ordinal) || word.Contains("MENU", StringComparison.Ordinal) || word.Contains("OPTION", StringComparison.Ordinal) || word is "OPT" or "LOPT" or "ROPT";

    // Everything but letters and digits is a gap.
    private static List<string> Words(string? binding)
    {
        var words = new List<string>();
        var word = new StringBuilder();
        foreach (char c in (binding ?? "") + " ")
        {
            if (char.IsLetterOrDigit(c))
                word.Append(char.ToUpperInvariant(c));
            else if (word.Length > 0)
            {
                words.Add(word.ToString());
                word.Clear();
            }
        }
        return words;
    }
}

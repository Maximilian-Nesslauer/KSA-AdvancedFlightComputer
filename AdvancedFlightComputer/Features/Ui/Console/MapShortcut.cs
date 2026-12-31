using System;
using System.Collections.Generic;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Logging;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

/// <summary>Alt+M opens and closes the mission planner over the map, unless an action of the game has Alt+M.</summary>
internal static class MapShortcut
{
    internal const string Key = "M";
    internal const string Name = "Alt+" + Key;

    private static string? _hint;
    private static bool _logged, _told;

    /// <summary>For the menu and the button. Empty while the game has the keys.</summary>
    public static string Hint => _hint ??= TakenBy() == null ? Name : "";

    /// <summary>Once a frame from AfcConsole.Draw, before PlannerMap.Check: that takes the Esc menu for a key that leaves the planner.</summary>
    public static void Poll()
    {
        ImGuiIOPtr io = ImGui.GetIO();
        // AltGr is Ctrl+Alt on many keyboards.
        if (!io.KeyAlt || io.KeyCtrl || io.KeyShift || io.KeySuper || io.WantTextInput || !ImGui.IsKeyPressed(ImGuiKey.M, false))
            return;
        if (Program.IsEditorOpen || (EscMenu.Open && !PlannerMap.Active))
            return;
        // Read at the press, so a change in the settings of the game counts at once.
        string? action = TakenBy();
        _hint = action == null ? Name : "";
        if (action == null)
            PlannerMap.Toggle();
        else if (!_told)
        {
            _told = true;
            AfcAlerts.Warning($"AFC: {Name} is {action} in the game. MISSION MAP is in the AFC menu.");
        }
    }

    public static void Reset()
    {
        _hint = null;
        _logged = false;
        _told = false;
    }

    /// <summary>The first action of the game whose binding may be Alt+M. The bindings with an M are logged once, because the format of the text is not known.</summary>
    private static string? TakenBy()
    {
        string? taken = null;
        var withKey = new List<string>();
        foreach (InputAction action in Enum.GetValues<InputAction>())
        {
            try
            {
                string text = Input.GetAssignmentString(action);
                if (KeyText.HasKey(text, Key))
                    withKey.Add($"{action} = '{text}'");
                if (KeyText.HasWithAlt(text, Key))
                    taken ??= action.ToString();
            }
            catch (Exception ex)
            {
                LogHelper.WarnOnce("afc-key:" + action, $"[AFC] The key of {action} could not be read: {ex.Message}");
            }
        }
        if (!_logged)
        {
            _logged = true;
            DefaultCategory.Log.Info($"[AFC] Game bindings with {Key}: {(withKey.Count > 0 ? string.Join(", ", withKey) : "none")}. {Name} {(taken == null ? "opens MISSION MAP" : "stays with " + taken)}.");
        }
        return taken;
    }
}

using AdvancedFlightComputer.Features.Ui.Console;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.HarnessTests.Framework;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// Alt+M opens the mission map only while no action of the game has it. The text of every binding is logged, because its format and the keys of the game are known only from a run.
public sealed class MapShortcutTest : AfcTest
{
    public override string Name => "afc-map-shortcut";

    protected override void Execute(TestContext t)
    {
        var taken = new List<string>();
        int texts = 0;
        foreach (InputAction action in Enum.GetValues<InputAction>())
        {
            string text;
            try
            {
                text = Input.GetAssignmentString(action);
            }
            catch (Exception ex) when (ex is not MissingMemberException and not TypeLoadException)
            {
                t.Info($"binding {action}: not readable, {ex.GetType().Name}: {ex.Message}");
                continue;
            }
            t.Info($"binding {action} = '{text}'{(KeyText.HasKey(text, MapShortcut.Key) ? " (has " + MapShortcut.Key + ")" : "")}");
            if (!string.IsNullOrWhiteSpace(text))
                texts++;
            if (KeyText.HasWithAlt(text, MapShortcut.Key))
                taken.Add($"{action} = '{text}'");
        }
        // Without any text the check below would pass on nothing.
        t.Check("the game has bindings to read", texts > 0, $"{texts} texts");
        t.Check($"no stock default is {MapShortcut.Name}", taken.Count == 0, string.Join(", ", taken));

        MapShortcut.Reset();
        try
        {
            t.Check("the hint shows the shortcut while it is free", MapShortcut.Hint == (taken.Count == 0 ? MapShortcut.Name : ""), MapShortcut.Hint);
        }
        finally
        {
            MapShortcut.Reset();
        }
    }
}

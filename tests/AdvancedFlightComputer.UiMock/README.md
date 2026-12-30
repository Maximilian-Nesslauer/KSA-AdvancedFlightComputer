# Planner UI mock

Shows the mission planner (map view, window, footer) without the game, to work on its look and text. The planner is the real one: the project compiles the sources of the mod by link, and the real engine solves the plans. Only the game is a stand-in. It needs the .NET SDK of `global.json` and no file of KSA.

It is not in `AdvancedFlightComputer.slnx`, so neither the mod build nor the release sees it. It checks nothing, the tests do that.

## Use

A window with mouse, wheel and keyboard (Windows, Linux, macOS):

```
dotnet watch run --project tests/AdvancedFlightComputer.UiMock -- window orbit
```

`dotnet watch` puts an edit of a method, in the mod or here, into the open window. A constant or the first value of a static field, such as those of `ConsoleStyleValues.cs`, needs a restart (`Ctrl+R` in the terminal). `dotnet run` does without the watching. Arguments: `window [scenario] [w] [h] [--scale 1.2]`, where the scale is the interface scale of the game.

| Input | Does |
| --- | --- |
| Right drag, wheel | Turns and zooms the map |
| `F1`, `F2` | Flies the next burn 1 % short, or exactly. Creates it first if there is none |
| `F3`, `Shift+F3` | Moves the clock on by 1 or 10 days. It stands still otherwise, except for 3 s after a burn |
| `F4` | Next scenario |
| `F5` | Opens the planner again after `X` |
| `F12` | Writes a PNG to the working directory |

A picture without a screen or a graphics card, on any system:

```
dotnet run -c Release --project tests/AdvancedFlightComputer.UiMock -- shot out.png correction all 1600 900
```

Arguments: `shot <out.png> <scenario> <page> <w> <h> [--scale 1.2] [--mouse x,y]`. Page 0 is the plan, 1 the first event, 2 the first leg, 3 the second event and so on. A list (`0,3`) or `all` writes `out-0.png`, `out-3.png`. `--mouse` hovers, for a tooltip. The exit code is 2 if the solver was not done after 5 minutes. The picture shows the page as it was then.

| Scenario | Shows |
| --- | --- |
| `plan` | A plan without a craft: Earth, past Venus, to an orbit at Mars |
| `orbit` | A craft in low Earth orbit before the departure to Mars |
| `correction` | The same craft 12 days after a departure 1 % short, with a correction due |
| `changed` | The same craft 40 days after a good departure, with an edit of the plan that it does not fly yet |
| `again` | The same craft on its way past Venus after a departure 5 % short that was not topped up. The page was closed when the rest of its plan was solved again |
| `deleted` | The same craft after its burn was deleted, let go by, and at last flown well, with the plan kept each time |
| `paused` | The same craft in a departure burn that is paused, goes on with a weak engine, waits for a stage and is then cut short, with one alert at the end |
| `saturn` | A craft about Titan before a tour to Rhea and Dione. The solver takes longest here |

They are in `Host/Scenarios.cs`: set the clock and the craft, edit the plan through `PlannerSession`, press the verbs, and `yield return` while the planner works. `again`, `deleted` and `paused` also check what the planner did, and stop with an error if it is not so.

## What is real

| Part | From |
| --- | --- |
| Engine, `PlannerSession`, `PlannerBurns`, `PlannerFrame`, `PlannerEntry` | Linked |
| Map camera, overlay, readouts, pages, `ConsoleUi`, canvas, all text rules | Linked |
| Frame of the planner window and its tiles (`AfcConsole.Map.cs`), footer (`ConsoleFooter.cs`) | Linked |
| `Shim/` | By hand: `Brutal.ImGui` and `Brutal.Numerics` on ImGui.NET. The game has its own build of ImGui, which may differ in details |
| `Game/ConsoleStyle.cs`, `Game/ConsoleWidgets.cs` | By hand: title strip, close button, buttons, combos, switches, input wells, tooltip cards. In the game KSA draws them |
| `Game/ConsoleStyleValues.cs` | **Guessed** colours and sizes |
| `Game/`, the rest | By hand: bodies, craft, orbits, clock, camera. The bodies are those of `mockup.json` of the planner tests |
| `Glue/AfcConsole.cs` | By hand: the entry of the page, `Body` and `ContentEdges` as in `AfcConsole.Window.cs`, `TransferPage.DrawMission` without its `VEHICLE` row, `PageKit.FlyNextNode` without its RCS and pointing checks |
| `Glue/Craft.cs` | By hand: comms, thrust, landing sites, hand-offs to the guidance pages, which only print a line |
| `Host/Stage.cs` | Mock only: discs, orbit lines and the green craft behind the plan |

Not here: the other pages, the docked console, saves, landing sites, the route search unless its native library is built, and burns that take time. A burn happens in one instant and a craft coasts on conics from sphere of influence to sphere of influence.

## The guessed look

KSA.dll holds the values of `ConsoleStyle` and `ConsoleWidgets`. The ones here are measured in the screenshots of `docs/images/console`. So trust the order, the text and the wrapping of a page only roughly to the letter, and check the final look in the game.

To put in the real ones, write them into `Game/ConsoleStyleValues.cs`, the only file with such values. Read them in a decompiler, or print them in the game: put this at the top of `AfcConsole.DrawMap` in a local build, open the planner once at interface scale 1, and copy the lines from the log.

```csharp
foreach (Type type in new[] { typeof(ConsoleStyle), typeof(ConsoleWidgets) })
{
    foreach (var p in type.GetProperties(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static))
        LogHelper.WarnOnce(type.Name + p.Name, $"{type.Name}.{p.Name} = {p.GetValue(null)}");
    foreach (var f in type.GetFields(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static))
        LogHelper.WarnOnce(type.Name + f.Name, $"{type.Name}.{f.Name} = {f.GetValue(null)}");
}
```

The heights of the fonts are `ImGui.GetFontSize()` after `PushLabelFont`, `PushValueFont` and `PushSignatureFont`.

The font is JetBrains Mono if it is installed, else Cascadia Mono, Consolas, DejaVu Sans Mono or Menlo, made as wide as JetBrains Mono. Set `AFC_MOCK_FONT` to the path of another `.ttf`, such as the one in the content of the game.

## When the build breaks

The real sources grow, and then the compiler names what the stand-ins lack:

- A new member of `PlannerBurns`, `PlannerMap` or another linked class needs nothing here.
- A new call to the game or to ImGui: add it to `Game/` or `Shim/`, with the name and the signature of the game. If a scenario should set the answer, make it an `internal` field of `Vehicle` (`Refusal`, `Stages`, `EngineRuns`).
- A new call to another part of AFC: link the file in the `.csproj` if it needs little, else add the member to `Glue/`.

using AdvancedFlightComputer.Features.LaunchTower;

// The launch tower declaration of a mod and the pure tower core: the parse of the real KSAStarship file and of bad entries, the subpart poses for actuator values, and the limiter with its interlocks, STOP, warp hold and restore.
internal static partial class Program
{
    private const string TowerPart = "KSAStarbase_Prefab_TowerA";

    private static string[] TowerFixtureLines()
        => File.ReadAllLines(Path.Combine(AppContext.BaseDirectory, "Fixtures", TowerDeclarationFile.FileName));

    private static TowerSpec? FixtureTower(out List<string> notes)
    {
        var towers = new List<TowerSpec>();
        notes = new List<string>();
        TowerDeclarationFile.Parse(TowerFixtureLines(), "KSAStarship/" + TowerDeclarationFile.FileName, towers, notes);
        return towers.Count == 1 ? towers[0] : null;
    }

    // Actuator values by index, from names; the rest are 0, the rest pose.
    private static double[] TowerValues(TowerSpec tower, params (string Name, double Value)[] named)
    {
        var values = new double[tower.Actuators.Length];
        foreach ((string name, double value) in named)
            values[tower.IndexOf(name)] = value;
        return values;
    }

    private static bool Near(double a, double b, double tolerance = 1e-9) => Math.Abs(a - b) <= tolerance;

    private static bool Near(TowerVec3 a, TowerVec3 b, double tolerance = 1e-9)
        => Near(a.X, b.X, tolerance) && Near(a.Y, b.Y, tolerance) && Near(a.Z, b.Z, tolerance);

    private static void LaunchTowerDeclarationRules()
    {
        TowerSpec? tower = FixtureTower(out List<string> notes);
        Check("the KSAStarship declaration reads with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the KSAStarship declaration has one tower", tower != null);
        if (tower == null)
            return;
        Check("the tower keeps its part, name, pad and pad-clear height", tower.PartId == TowerPart && tower.Name == "OLIT-1"
            && tower.Pad == "Starbase OLM A" && tower.PadClearM == 150.0 && !tower.Aero);
        Check("the booster axis is 32 m east of the tower root", tower.BoosterAxis is { } axis && Near(axis, new TowerVec3(0.0, 32.0, 0.0)));
        Check("the tower has four actuators", tower.Actuators.Length == 4, tower.Actuators.Length.ToString());
        if (tower.Actuators.Length != 4)
            return;
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        Check("every actuator is found by name", carriage >= 0 && port >= 0 && stbd >= 0 && qd >= 0);
        Check("the arms ride the carriage, which comes first", tower.Actuators[port].Parent == carriage && tower.Actuators[stbd].Parent == carriage
            && carriage < port && carriage < stbd && tower.Actuators[carriage].Parent == -1 && tower.Actuators[qd].Parent == -1);
        ActuatorSpec c = tower.Actuators[carriage], s = tower.Actuators[stbd], q = tower.Actuators[qd];
        Check("the carriage translates up with its limits, speeds and display base", c.Kind == ActuatorKind.Translate && Near(c.Axis, new TowerVec3(1, 0, 0))
            && c.Min == -45 && c.Max == 49 && c.Rate == 2 && c.Accel == 2 && c.ContactRate == 1.2 && c.Display(0.0) == 80.0 && c.Unit == "m" && c.SubpartId == "KSAStarbase_Subpart_Carriage");
        Check("the starboard arm hinges about -X through its pivot", s.Kind == ActuatorKind.Hinge && Near(s.Axis, new TowerVec3(-1, 0, 0))
            && s.Pivot is { } sp && Near(sp, new TowerVec3(80, 10.5, -0.35)) && s.Label == "STARBOARD ARM" && s.Unit == "deg");
        Check("the QD arm runs 0 to 80 deg and shows -80 at rest", q.Min == 0 && q.Max == 80 && q.Display(0.0) == -80.0 && q.ContactRate == 2);
        Check("the QD interlock reads", tower.Interlocks.Length == 1 && tower.Interlocks[0] is { } rule && rule.Guard == qd && rule.Blocks == carriage
            && rule.ClearBelow && rule.ClearAt == 5 && rule.From == 5.5 && rule.To == 50);
        Check("the five presets read", tower.Presets.Length == 5 && tower.Preset("PARK") != null && tower.Preset("PRE-LAUNCH") != null
            && tower.Preset("LAUNCH") != null && tower.Preset("CLOSE") != null);
        PresetSpec? catchReady = tower.Preset("CATCH-READY");
        Check("CATCH-READY keeps its four values", catchReady != null && catchReady.Values.Length == 4
            && catchReady.Values.Contains((qd, 0.0)) && catchReady.Values.Contains((carriage, 20.0)) && catchReady.Values.Contains((port, -35.0)) && catchReady.Values.Contains((stbd, -35.0)));
        Check("CLOSE names only the arms", tower.Preset("CLOSE") is { } close && close.Values.Length == 2 && close.Values.All(v => v.Actuator == port || v.Actuator == stbd));

        // A rider declared before what it rides on comes after it, and a chain of riders keeps its order.
        string[] reordered =
        [
            "format = 1",
            "[[tower]]", "part = \"T\"", "name = \"T\"",
            "[[actuator]]", "part = \"T\"", "name = \"TIP\"", "subpart = \"S3\"", "kind = \"hinge\"", "axisX = 0", "axisY = 0", "axisZ = 2",
            "pivotX = 0", "pivotY = 5", "pivotZ = 0", "rides = \"ARM\"", "min = -10", "max = 10", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"ARM\"", "subpart = \"S2\"", "kind = \"hinge\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "pivotX = 0", "pivotY = 1", "pivotZ = 0", "rides = \"LIFT\"", "min = -10", "max = 10", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"LIFT\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "min = 0", "max = 10", "rate = 1",
        ];
        var sortedTowers = new List<TowerSpec>();
        var sortedNotes = new List<string>();
        TowerDeclarationFile.Parse(reordered, "Test/" + TowerDeclarationFile.FileName, sortedTowers, sortedNotes);
        TowerSpec? chain = sortedTowers.Count == 1 ? sortedTowers[0] : null;
        Check("riders are sorted after what they ride", chain != null && chain.Actuators.Length == 3 && chain.Actuators[0].Name == "LIFT"
            && chain.Actuators[1].Name == "ARM" && chain.Actuators[1].Parent == 0 && chain.Actuators[2].Name == "TIP" && chain.Actuators[2].Parent == 1,
            chain == null ? string.Join(" | ", sortedNotes) : string.Join(",", chain.Actuators.Select(a => $"{a.Name}<{a.Parent}")));
        Check("an axis is made unit length, a translate needs no pivot, and accel defaults to rate", chain != null && Near(chain.Actuators[2].Axis, new TowerVec3(0, 0, 1))
            && chain.Actuators[0].Pivot == null && chain.Actuators[0].Accel == 1 && chain.Actuators[1].Unit == "deg" && chain.Actuators[0].Unit == "m" && sortedNotes.Count == 0,
            string.Join(" | ", sortedNotes));

        string[] bad =
        [
            "format = 1",
            "colour = \"red\"",
            "[[tower]]", "part = \"T\"", "name = \"T\"", "padClearM = 120", "flavour = 1",
            "[[tower]]", "part = \"T\"", "name = \"Again\"",
            "[[tower]]", "name = \"NoPart\"",
            "[[tower]]", "part = \"Thin\"", "name = \"Thin\"", "boosterAxisX = 1",
            "[[preset]]", "part = \"Thin\"", "name = \"P\"", "values = \"A=0\"",
            "[[mount]]", "part = \"T\"",
            "[[actuator]]", "part = \"T\"", "name = \"GOOD\"", "subpart = \"S0\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"Elsewhere\"", "name = \"X\"",
            "[[actuator]]", "part = \"T\"", "name = \"NORATE\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1",
            "[[actuator]]", "part = \"T\"", "name = \"OFFREST\"", "subpart = \"S2\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = 1", "max = 2", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"NOPIVOT\"", "subpart = \"S3\"", "kind = \"hinge\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"SPIN\"", "subpart = \"S4\"", "kind = \"spin\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"ORPHAN\"", "subpart = \"S5\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1", "rides = \"NOBODY\"",
            "[[actuator]]", "part = \"T\"", "name = \"LOOPA\"", "subpart = \"S6\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1", "rides = \"LOOPB\"",
            "[[actuator]]", "part = \"T\"", "name = \"LOOPB\"", "subpart = \"S7\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1", "rides = \"LOOPA\"",
            "[[actuator]]", "part = \"T\"", "name = \"GOOD\"", "subpart = \"S8\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = 1",
            "[[actuator]]", "part = \"T\"", "name = \"ZEROAXIS\"", "subpart = \"S9\"", "kind = \"translate\"", "axisX = 0", "axisY = 0", "axisZ = 0", "min = -1", "max = 1", "rate = \"fast\"",
            "[[interlock]]", "part = \"T\"", "guard = \"GOOD\"", "blocks = \"GOOD\"", "guardClearMax = 0", "from = 0", "to = 1",
            "[[interlock]]", "part = \"T\"", "guard = \"GOOD\"", "blocks = \"NORATE\"", "guardClearMax = 0", "guardClearMin = 0", "from = 0", "to = 1",
            "[[preset]]", "part = \"T\"", "name = \"FAR\"", "values = \"GOOD=5\"",
            "[[preset]]", "part = \"T\"", "name = \"WHO\"", "values = \"NOBODY=0\"",
            "[[preset]]", "part = \"T\"", "name = \"OK\"", "values = \"GOOD=0.5;\"",
            "[[preset]]", "part = \"T\"", "name = \"OK\"", "values = \"GOOD=0\"",
            "this is not a key",
        ];
        var badTowers = new List<TowerSpec>();
        var badNotes = new List<string>();
        bool threw = false;
        try
        {
            TowerDeclarationFile.Parse(bad, "Bad/" + TowerDeclarationFile.FileName, badTowers, badNotes);
        }
        catch (Exception)
        {
            threw = true;
        }
        Check("a file full of bad entries does not throw", !threw);
        TowerSpec? kept = badTowers.Count == 1 ? badTowers[0] : null;
        Check("the good tower, actuator and preset of a bad file stay", kept != null && kept.PartId == "T" && kept.PadClearM == 120
            && kept.Actuators.Length == 1 && kept.Actuators[0].Name == "GOOD" && kept.Interlocks.Length == 0 && kept.Presets.Length == 1 && kept.Presets[0].Name == "OK"
            && kept.Presets[0].Values.Length == 1 && kept.Presets[0].Values[0] == (0, 0.5),
            kept == null ? $"{badTowers.Count} towers" : $"{kept.Actuators.Length} actuators, {kept.Interlocks.Length} interlocks, {kept.Presets.Length} presets");
        string all = string.Join(" | ", badNotes);
        bool Noted(string text) => badNotes.Exists(n => n.Contains(text, StringComparison.Ordinal));
        Check("a top-level key other than format is a note", Noted(":2: the key 'colour'"), all);
        Check("an unknown key in a kept table is a note", Noted("flavour"), all);
        Check("a second tower for one part is a note", Noted("an earlier [[tower]] in this file declares that part"), all);
        Check("a tower with no part is a note", Noted("a tower is left out, because it has no part"), all);
        Check("a partial booster axis is a note", Noted("only some of boosterAxisX"), all);
        Check("an unknown table is a note", Noted("'[[mount]]' is not one AFC reads"), all);
        Check("an actuator on an undeclared part is a note", Noted("names the part 'Elsewhere'"), all);
        Check("an actuator with no rate is a note", Noted("'NORATE' is left out because it has no rate"), all);
        Check("a range that leaves out the rest pose is a note", Noted("'OFFREST' is left out because it has a range that does not hold 0"), all);
        Check("a hinge with no pivot is a note", Noted("'NOPIVOT' is left out because it has no pivot"), all);
        Check("an unknown kind is a note", Noted("kind 'spin'"), all);
        Check("riding an actuator that is not there is a note", Noted("'ORPHAN' is left out because it rides 'NOBODY'"), all);
        Check("riding in a loop is a note for each actuator in it", Noted("'LOOPA' is left out because what it rides on rides round in a loop") && Noted("'LOOPB' is left out because what it rides on rides round in a loop"), all);
        Check("a second actuator with one name is a note", Noted("the name of an earlier actuator"), all);
        Check("a zero axis and a text rate are one note", badNotes.Count(n => n.Contains("'ZEROAXIS'", StringComparison.Ordinal)) == 1 && Noted("an axis of zero length, rate 'fast'"), all);
        Check("an interlock of an actuator on itself is a note", Noted("the same actuator as guard and blocks"), all);
        Check("an interlock with both clear ends, on a dropped actuator, is a note", Noted("blocks 'NORATE', which is not an actuator of this tower") && Noted("not exactly one of guardClearMax and guardClearMin"), all);
        Check("a preset outside the range is a note", Noted("'FAR' is left out because it has GOOD = 5, outside -1 to 1"), all);
        Check("a preset of an unknown actuator is a note", Noted("a value for 'NOBODY'"), all);
        Check("a second preset with one name is a note", Noted("the preset 'OK' is left out because an earlier preset"), all);
        Check("a line that is not key = value is a note", Noted("'this is not a key' is not key = value"), all);
        Check("a tower with a partial axis is left out, and takes its tables with it under one note", !badTowers.Exists(t => t.PartId == "Thin")
            && badNotes.Count(n => n.Contains("'Thin'", StringComparison.Ordinal)) == 1, all);

        var futureTowers = new List<TowerSpec>();
        var futureNotes = new List<string>();
        TowerDeclarationFile.Parse(["format = 2", "[[tower]]", "part = \"Z\"", "name = \"Z\""], "Future/" + TowerDeclarationFile.FileName, futureTowers, futureNotes);
        Check("a later format is ignored with one note", futureTowers.Count == 0 && futureNotes.Count == 1 && futureNotes[0].Contains("format 2"), string.Join(" | ", futureNotes));

        // Two mods that declare one part: manifest order decides, and the second is a note.
        string root = Path.Combine(Path.GetTempPath(), "afc-tower-checks-" + Guid.NewGuid().ToString("N"));
        try
        {
            string first = Path.Combine(root, "First"), second = Path.Combine(root, "Second"), none = Path.Combine(root, "None");
            Directory.CreateDirectory(first);
            Directory.CreateDirectory(second);
            Directory.CreateDirectory(none);
            File.WriteAllLines(Path.Combine(first, TowerDeclarationFile.FileName), TowerFixtureLines());
            File.WriteAllLines(Path.Combine(second, TowerDeclarationFile.FileName), TowerFixtureLines());
            var folderNotes = new List<string>();
            List<TowerSpec> fromFolders = TowerDeclarationFile.ReadFolders([("First", first), ("Second", second), ("None", none), ("Missing", Path.Combine(root, "Missing"))], folderNotes, out int files);
            Check("a part that two mods declare keeps the first", files == 2 && fromFolders.Count == 1 && fromFolders[0].Source == "First/" + TowerDeclarationFile.FileName
                && folderNotes.Count == 1 && folderNotes[0].Contains("First/" + TowerDeclarationFile.FileName + " already declares"), string.Join(" | ", folderNotes));
            List<TowerSpec> empty = TowerDeclarationFile.ReadFolders([("None", none)], new List<string>(), out int noFiles);
            Check("folders with no declaration give no towers", empty.Count == 0 && noFiles == 0);
        }
        finally
        {
            try
            {
                Directory.Delete(root, true);
            }
            catch (IOException)
            {
            }
        }
    }

    private static void LaunchTowerKinematicsRules()
    {
        TowerVec3 x = new(1, 0, 0);
        TowerRigid quarter = TowerKinematics.Hinge(x, new TowerVec3(0, 1, 0), Math.PI / 2);
        Check("a hinge turns a point right-handed about its pivot", Near(quarter.Apply(new TowerVec3(0, 2, 0)), new TowerVec3(0, 1, 1)));
        Check("a hinge leaves its pivot where it is", Near(quarter.Apply(new TowerVec3(5, 1, 0)), new TowerVec3(5, 1, 0)));

        TowerQuat qa = TowerQuat.AxisAngle(x, Math.PI / 2), qb = TowerQuat.AxisAngle(new TowerVec3(0, 0, 1), Math.PI / 2);
        TowerVec3 p = new(0.3, 1.0, -0.7);
        Check("Then turns by the first and then the second", Near(TowerQuat.Then(qa, qb).Rotate(p), qb.Rotate(qa.Rotate(p))));
        // The game's doubleQuat.Concatenate(x 90, z 90) has all four components 0.5 (checked against Brutal.Numerics).
        TowerQuat both = TowerQuat.Then(qa, qb);
        Check("Then has the component order of doubleQuat.Concatenate", Near(both.X, 0.5) && Near(both.Y, 0.5) && Near(both.Z, 0.5) && Near(both.W, 0.5), both.ToString());

        TowerSpec? tower = FixtureTower(out _);
        if (tower == null || tower.Actuators.Length != 4)
        {
            Check("the fixture tower reads for the kinematics checks", false);
            return;
        }
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        TowerVec3[] pivots = TowerKinematics.Pivots(tower.Actuators, _ => new TowerVec3(99, 99, 99));
        Check("declared pivots win over the rest position", Near(pivots[port], new TowerVec3(80, 10.5, 0.35)));
        var values = new double[4];
        values[carriage] = 10.0;
        values[port] = -35.0;
        values[stbd] = -35.0;
        values[qd] = 40.0;
        var d = new TowerRigid[4];
        TowerKinematics.Compose(tower.Actuators, pivots, values, d);

        double t = -35.0 * TowerKinematics.DegToRad;
        TowerVec3 armPoint = new(80, 30, 0.35);
        TowerVec3 expected = new(90, 10.5 + 19.5 * Math.Cos(t), 0.35 + 19.5 * Math.Sin(t));
        Check("a port arm point swings about its pivot and rides the carriage up", Near(d[port].Apply(armPoint), expected, 1e-9), d[port].Apply(armPoint).ToString());
        TowerVec3 pivotNow = d[port].Apply(pivots[port]);
        Check("the port pivot moves with the carriage only", Near(pivotNow, pivots[port] + new TowerVec3(10, 0, 0)));
        TowerVec3 stbdPoint = new(80, 30, -0.35);
        TowerVec3 stbdExpected = new(90, 10.5 + 19.5 * Math.Cos(-t), -0.35 + 19.5 * Math.Sin(-t));
        Check("the starboard arm turns about -X, so the same value swings it the other way", Near(d[stbd].Apply(stbdPoint), stbdExpected, 1e-9), d[stbd].Apply(stbdPoint).ToString());
        Check("the carriage only translates", Near(d[carriage].Apply(armPoint), armPoint + new TowerVec3(10, 0, 0)) && d[carriage].R == TowerQuat.Identity);
        Check("the arm's orientation is its own hinge, unchanged by the carriage", Near(d[port].R.Rotate(p), TowerQuat.AxisAngle(x, t).Rotate(p)));
        Check("the QD arm does not ride the carriage", Near(d[qd].Apply(pivots[qd]), pivots[qd]));
        Array.Clear(values);
        TowerKinematics.Compose(tower.Actuators, pivots, values, d);
        Check("all values 0 is the rest pose", d.All(r => Near(r.Apply(armPoint), armPoint)));

        // A hinge that rides a hinge: the child's displacement is its own move followed by its parent's.
        var lift = new ActuatorSpec("A", "A", "SA", ActuatorKind.Hinge, new TowerVec3(0, 0, 1), new TowerVec3(0, 0, 0), "", -1, -90, 90, 1, 1, null, 0, "deg");
        var tip = new ActuatorSpec("B", "B", "SB", ActuatorKind.Hinge, new TowerVec3(1, 0, 0), new TowerVec3(0, 4, 0), "A", 0, -90, 90, 1, 1, null, 0, "deg");
        ActuatorSpec[] pair = [lift, tip];
        TowerVec3[] pairPivots = [lift.Pivot!.Value, tip.Pivot!.Value];
        var pairD = new TowerRigid[2];
        TowerKinematics.Compose(pair, pairPivots, [90.0, 90.0], pairD);
        // B turns (0, 5, 0) about X through (0, 4, 0) to (0, 4, 1); A then turns that 90 deg about Z to (-4, 0, 1).
        Check("a hinge on a hinge composes child first, then parent", Near(pairD[1].Apply(new TowerVec3(0, 5, 0)), new TowerVec3(-4, 0, 1), 1e-12), pairD[1].Apply(new TowerVec3(0, 5, 0)).ToString());
    }

    // Runs the limiter for up to `seconds` and gives the largest speed and speed change per second seen, checking `invariant` after every step.
    private static (double MaxSpeed, double MaxAccel, double Seconds, bool Held) RunTower(TowerSpec spec, TowerMotion m, int actuator, double seconds, double dt,
        Func<TowerMotion, bool>? invariant = null, bool nearContact = false)
    {
        double maxSpeed = 0, maxAccel = 0, time = 0;
        bool held = true;
        var before = new double[m.Count];
        while (time < seconds)
        {
            Array.Copy(m.Velocity, before, m.Count);
            bool moved = TowerLimiter.Step(spec, m, dt, false, nearContact);
            time += dt;
            maxSpeed = Math.Max(maxSpeed, Math.Abs(m.Velocity[actuator]));
            maxAccel = Math.Max(maxAccel, Math.Abs(m.Velocity[actuator] - before[actuator]) / dt);
            if (invariant != null && !invariant(m))
                held = false;
            if (!moved && !m.Moving && Enumerable.Range(0, m.Count).All(i => m.Current[i] == m.Command[i] || m.WaitingFor[i] >= 0))
                break;
        }
        return (maxSpeed, maxAccel, time, held);
    }

    private static void LaunchTowerLimiterRules()
    {
        TowerSpec? tower = FixtureTower(out _);
        if (tower == null || tower.Actuators.Length != 4 || tower.Interlocks.Length != 1)
        {
            Check("the fixture tower reads for the limiter checks", false);
            return;
        }
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        ActuatorSpec c = tower.Actuators[carriage];
        const double Dt = 1.0 / 60.0;

        // A long move keeps to the rate and the acceleration and lands on the command at rest, without passing it.
        var m = new TowerMotion(4);
        double peak = 0;
        TowerLimiter.SetCommand(tower, m, carriage, -40.0);
        var run = RunTower(tower, m, carriage, 60, Dt, s =>
        {
            peak = Math.Min(peak, s.Current[carriage]);
            return s.Current[carriage] >= -40.0;
        });
        Check("a carriage move never passes its command", run.Held && peak >= -40.0);
        Check("a carriage move keeps to its rate", run.MaxSpeed <= c.Rate + 1e-9, run.MaxSpeed.ToString("R"));
        Check("a carriage move keeps to its acceleration", run.MaxAccel <= c.Accel + 1e-6, run.MaxAccel.ToString("R"));
        Check("a carriage move ends on its command at rest", m.Current[carriage] == -40.0 && m.Velocity[carriage] == 0.0 && !m.Moving);
        // 40 m at 2 m/s with 1 s to reach full speed and 1 s to stop: 21 s, and a little more for the discrete steps.
        Check("a carriage move takes about the time of its rate and acceleration", run.Seconds > 20.5 && run.Seconds < 21.6, run.Seconds.ToString("F2"));
        Check("a tower at rest on its commands does not move", !TowerLimiter.Step(tower, m, Dt));

        // Frame-time jitter and a short move that never reaches full speed: it lands without passing, and its speed never changes by more than one step of acceleration at the longest step.
        foreach ((double[] steps, string what) in new[] { (new[] { 1 / 60.0, 1 / 50.0, 1 / 72.0, 0.0, 1 / 55.0 }, "frame jitter"), (new[] { 1 / 60.0, 1 / 20.0, 1 / 144.0, 1 / 30.0 }, "ragged steps") })
        {
            var ragged = new TowerMotion(4);
            TowerLimiter.SetCommand(tower, ragged, port, -0.7);
            double maxChange = 0, lowest = 0, maxAccel = 0;
            for (int i = 0; i < 2000 && (ragged.Moving || ragged.Current[port] != -0.7); i++)
            {
                double step = steps[i % steps.Length];
                double v0 = ragged.Velocity[port];
                TowerLimiter.Step(tower, ragged, step);
                maxChange = Math.Max(maxChange, Math.Abs(ragged.Velocity[port] - v0));
                if (step > 0)
                    maxAccel = Math.Max(maxAccel, Math.Abs(ragged.Velocity[port] - v0) / step);
                lowest = Math.Min(lowest, ragged.Current[port]);
            }
            Check("a short hinge move with " + what + " lands without passing", ragged.Current[port] == -0.7 && lowest >= -0.7, $"{ragged.Current[port]:R} lowest {lowest:R}");
            Check("a short hinge move with " + what + " changes speed by at most one longest step of acceleration", maxChange <= tower.Actuators[port].Accel * steps.Max() + 1e-9, maxChange.ToString("R"));
            if (what == "frame jitter")
                Check("a short hinge move with frame jitter keeps to its acceleration on every step", maxAccel <= tower.Actuators[port].Accel + 1e-6, maxAccel.ToString("R"));
        }

        // A command behind a moving actuator turns it round within its acceleration.
        var back = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, back, carriage, -30.0);
        RunTower(tower, back, carriage, 5, Dt);
        TowerLimiter.SetCommand(tower, back, carriage, -2.0);
        var turn = RunTower(tower, back, carriage, 60, Dt);
        Check("a reversed command turns round within the acceleration and lands", turn.MaxAccel <= c.Accel + 1e-6 && back.Current[carriage] == -2.0 && back.Velocity[carriage] == 0.0,
            $"{turn.MaxAccel:R} at {back.Current[carriage]:R}");

        // STOP holds every actuator where it is.
        var stop = new TowerMotion(4);
        TowerLimiter.ApplyPreset(tower, stop, tower.Preset("PRE-LAUNCH")!);
        TowerLimiter.SetCommand(tower, stop, carriage, -20.0);
        RunTower(tower, stop, carriage, 3, Dt);
        double[] at = (double[])stop.Current.Clone();
        TowerLimiter.Stop(stop);
        bool movedAfterStop = TowerLimiter.Step(tower, stop, Dt);
        Check("STOP keeps every actuator where it was", !movedAfterStop && !stop.Moving && stop.Current.SequenceEqual(at) && stop.Command.SequenceEqual(at) && at[carriage] < 0 && at[qd] > 0);

        // Warp hold: nothing moves and the commands wait.
        var warp = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, warp, carriage, 30.0);
        RunTower(tower, warp, carriage, 2, Dt);
        double before = warp.Current[carriage];
        bool movedHeld = false;
        for (int i = 0; i < 600; i++)
            movedHeld |= TowerLimiter.Step(tower, warp, 4.0 * Dt, held: true);
        Check("the warp hold freezes motion and keeps the command", !movedHeld && warp.Current[carriage] == before && warp.Velocity[carriage] == 0.0 && warp.Command[carriage] == 30.0);
        var resumed = RunTower(tower, warp, carriage, 60, Dt);
        Check("after the warp hold the move resumes from rest within its acceleration", warp.Current[carriage] == 30.0 && resumed.MaxAccel <= c.Accel + 1e-6);

        // Near another vehicle the carriage keeps to its contact rate.
        var slow = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, slow, carriage, 30.0);
        var contact = RunTower(tower, slow, carriage, 60, Dt, nearContact: true);
        Check("near contact the carriage keeps to its contact rate", contact.MaxSpeed <= 1.2 + 1e-9 && contact.MaxSpeed > 1.1 && slow.Current[carriage] == 30.0, contact.MaxSpeed.ToString("R"));

        InterlockSpec rule = tower.Interlocks[0];
        bool Safe(TowerMotion s) => rule.GuardClear(s.Current[qd]) || !rule.InBand(s.Current[carriage]);

        // QD out: the carriage stops at the bottom of the band and says what it waits for.
        var qdOut = new TowerMotion(4);
        TowerLimiter.Restore(tower, qdOut, TowerValues(tower, ("QD", 80.0)));
        TowerLimiter.SetCommand(tower, qdOut, carriage, 20.0);
        double highest = 0;
        var held = RunTower(tower, qdOut, carriage, 60, Dt, s =>
        {
            highest = Math.Max(highest, s.Current[carriage]);
            return Safe(s);
        });
        Check("with the QD arm out the carriage cannot go above the band's start", held.Held && highest <= rule.From && qdOut.Current[carriage] == rule.From && qdOut.Velocity[carriage] == 0.0,
            $"highest {highest:R}");
        Check("the held carriage waits for the QD arm", qdOut.WaitingFor[carriage] == qd && qdOut.Command[carriage] == 20.0);
        Check("the carriage stopped at the band within its acceleration", held.MaxAccel <= c.Accel + 1e-6, held.MaxAccel.ToString("R"));

        // Carriage in the band: the QD arm cannot leave clear.
        var inBand = new TowerMotion(4);
        TowerLimiter.Restore(tower, inBand, TowerValues(tower, ("CARRIAGE", 20.0)));
        TowerLimiter.SetCommand(tower, inBand, qd, 80.0);
        double qdHighest = 0;
        var qdHeld = RunTower(tower, inBand, qd, 60, Dt, s =>
        {
            qdHighest = Math.Max(qdHighest, s.Current[qd]);
            return Safe(s);
        });
        Check("with the carriage in the band the QD arm cannot leave clear", qdHeld.Held && qdHighest <= rule.ClearAt && inBand.Current[qd] == rule.ClearAt, $"highest {qdHighest:R}");
        Check("the held QD arm waits for the carriage", inBand.WaitingFor[qd] == carriage);
        // Moving the carriage out of the band then lets the QD arm out.
        TowerLimiter.SetCommand(tower, inBand, carriage, 0.0);
        RunTower(tower, inBand, carriage, 120, Dt, Safe);
        Check("once the carriage leaves the band the QD arm goes out", inBand.Current[carriage] == 0.0 && inBand.Current[qd] == 80.0 && inBand.WaitingFor[qd] == -1);

        // A QD arm out of clear may always come back toward clear, even with the carriage in the band.
        var broken = new TowerMotion(4);
        broken.Current[carriage] = broken.Command[carriage] = 20.0;
        broken.Current[qd] = broken.Command[qd] = 40.0;
        TowerLimiter.SetCommand(tower, broken, qd, 60.0);
        TowerLimiter.Step(tower, broken, Dt);
        Check("a guard outside clear may not move further away while the band is taken", broken.Current[qd] == 40.0);
        TowerLimiter.SetCommand(tower, broken, qd, 0.0);
        RunTower(tower, broken, qd, 60, Dt);
        Check("a guard outside clear may always move toward clear", broken.Current[qd] == 0.0);

        // CATCH-READY from PRE-LAUNCH: the QD arm retracts first, then the carriage climbs; and back again. No step breaks the rule, and the hand-offs need no sudden stop.
        var sequence = new TowerMotion(4);
        TowerLimiter.Restore(tower, sequence, TowerValues(tower, ("QD", 80.0)));
        TowerLimiter.ApplyPreset(tower, sequence, tower.Preset("CATCH-READY")!);
        double worstAccel = 0;
        bool safe = true;
        for (int round = 0; round < 2; round++)
        {
            for (int i = 0; i < 60 * 120; i++)
            {
                double[] v0 = (double[])sequence.Velocity.Clone();
                TowerLimiter.Step(tower, sequence, Dt);
                for (int k = 0; k < 4; k++)
                    worstAccel = Math.Max(worstAccel, Math.Abs(sequence.Velocity[k] - v0[k]) / Dt / tower.Actuators[k].Accel);
                safe &= Safe(sequence);
            }
            if (round == 0)
            {
                Check("CATCH-READY from PRE-LAUNCH ends at its preset", sequence.Current[qd] == 0.0 && sequence.Current[carriage] == 20.0
                    && sequence.Current[port] == -35.0 && sequence.Current[stbd] == -35.0, string.Join(",", sequence.Current));
                TowerLimiter.ApplyPreset(tower, sequence, tower.Preset("PRE-LAUNCH")!);
            }
        }
        Check("PRE-LAUNCH from CATCH-READY brings the carriage down before the QD arm goes out", sequence.Current[qd] == 80.0 && sequence.Current[carriage] == 0.0, string.Join(",", sequence.Current));
        Check("no step of the two presets breaks the interlock", safe);
        Check("the interlock hand-offs keep every actuator to its acceleration", worstAccel <= 1.0 + 1e-6, worstAccel.ToString("R"));

        // Restore: values inside their ranges, at rest, and a broken pair puts the guard at its clear end.
        var restored = new TowerMotion(4);
        bool changed = TowerLimiter.Restore(tower, restored, TowerValues(tower, ("CARRIAGE", 100.0), ("PORT", double.NaN), ("STBD", -10.0), ("QD", 80.0)));
        Check("restore clamps to the ranges and makes a bad value the rest pose", changed && restored.Current[carriage] == c.Max && restored.Current[port] == 0.0 && restored.Current[stbd] == -10.0);
        Check("restore of a carriage in the band with the QD arm out retracts the QD arm and keeps the carriage", restored.Current[qd] == 0.0 && restored.Current[carriage] == 49.0);
        Check("restore starts nothing", restored.Command.SequenceEqual(restored.Current) && !restored.Moving && !TowerLimiter.Step(tower, restored, Dt));
        var clean = new TowerMotion(4);
        Check("restore of a valid set changes nothing", !TowerLimiter.Restore(tower, clean, TowerValues(tower, ("CARRIAGE", -12.5), ("PORT", -20.0), ("STBD", -20.0))) && clean.Current[carriage] == -12.5);
        var shortList = new TowerMotion(4);
        Check("restore of a short list fills in the rest pose and says so", TowerLimiter.Restore(tower, shortList, [1.0]) && shortList.Current[0] == 1.0 && shortList.Current.Skip(1).All(v => v == 0.0));

        var clamp = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, clamp, carriage, 500.0);
        TowerLimiter.SetCommand(tower, clamp, qd, -5.0);
        Check("a command is clamped to the actuator's range", clamp.Command[carriage] == c.Max && clamp.Command[qd] == 0.0);
        Check("a bad command is refused", !TowerLimiter.SetCommand(tower, clamp, carriage, double.NaN) && !TowerLimiter.SetCommand(tower, clamp, 9, 1.0));
        Check("a pose waits for a quantum while moving, and lands when it rests", !TowerLimiter.ShouldPose(c, 1.0, 1.0005, 0.5) && TowerLimiter.ShouldPose(c, 1.0, 1.0015, 0.5)
            && TowerLimiter.ShouldPose(c, 1.0, 1.0004, 0.0) && !TowerLimiter.ShouldPose(c, 1.0, 1.0, 0.0));
    }
    // The save sidecar: positions only, by actuator name, through the text and back; a bad record is skipped with a note.
    private static void LaunchTowerSaveRules()
    {
        TowerSpec tower = FixtureTower(out _)!;
        var records = new List<TowerSaveRecord>
        {
            new("Starbase \"A\"", TowerPart, 0, [("CARRIAGE", -12.5), ("PORT", -20.000000000000004), ("STBD", -20.0), ("QD", 0.1 + 0.2)]),
            new("Other", TowerPart, 1, [("QD", 80.0)]),
        };
        var text = new StringWriter();
        TowerSaveText.Write(text, records);
        var notes = new List<string>();
        List<TowerSaveRecord> back = TowerSaveText.Parse(text.ToString().Split('\n'), notes);
        Check("the sidecar reads back with no notes", notes.Count == 0, string.Join(" | ", notes));
        Check("the sidecar keeps every record and its key", back.Count == 2 && back[0].Vehicle == "Starbase \"A\"" && back[0].Part == TowerPart
            && back[0].Ordinal == 0 && back[1].Ordinal == 1);
        Check("the sidecar keeps every value exactly", back[0].Values.SequenceEqual(records[0].Values) && back[1].Values.SequenceEqual(records[1].Values));
        double[] saved = TowerSaveText.ByActuator(tower, back[1].Values, notes);
        Check("an actuator the record leaves out is the rest pose on restore", double.IsNaN(saved[tower.IndexOf("CARRIAGE")]) && saved[tower.IndexOf("QD")] == 80.0
            && notes.Count == 0);
        var motion = new TowerMotion(tower.Actuators.Length);
        TowerLimiter.Restore(tower, motion, saved);
        Check("a restored record starts nothing", motion.Current[tower.IndexOf("QD")] == 80.0 && motion.Current[tower.IndexOf("CARRIAGE")] == 0.0
            && motion.Command.SequenceEqual(motion.Current) && !motion.Moving);

        var unknown = new List<string>();
        TowerSaveText.ByActuator(tower, [("WINCH", 1.0)], unknown);
        Check("a name the tower does not know gets a note", unknown.Count == 1 && unknown[0].Contains("WINCH"));

        var badNotes = new List<string>();
        List<TowerSaveRecord> bad = TowerSaveText.Parse(new[]
        {
            "format = 1",
            "[[tower]]", "vehicle = \"A\"", "part = \"P\"", "ordinal = -1", "values = \"QD=1\"",
            "[[tower]]", "vehicle = \"B\"", "part = \"P\"", "ordinal = 0", "values = \"QD=x;PORT=2\"",
            "[[other]]", "key = 1",
        }, badNotes);
        Check("a record without a valid ordinal is skipped, a bad value is left out, another table is noted",
            bad.Count == 1 && bad[0].Vehicle == "B" && bad[0].Values.Count == 1 && bad[0].Values[0] == ("PORT", 2.0) && badNotes.Count == 3, string.Join(" | ", badNotes));
        var formatNotes = new List<string>();
        Check("a file of another format restores nothing", TowerSaveText.Parse(new[] { "format = 2", "[[tower]]", "vehicle = \"A\"", "part = \"P\"", "ordinal = 0", "values = \"QD=1\"" }, formatNotes).Count == 0
            && formatNotes.Count == 1);
    }
}

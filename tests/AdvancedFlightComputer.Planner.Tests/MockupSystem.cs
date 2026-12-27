using System.Text.Json;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

/// <summary>The bodies of the mock-up, for the checks of the planner and of the route search.</summary>
internal static class MockupSystem
{
    private static V3 Vec(JsonElement e) => new(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble());

    public static PlanSystem Read(JsonElement root)
    {
        var bodies = new List<PlanBody>();
        var made = new Dictionary<string, PlanBody>();
        foreach (JsonElement b in root.GetProperty("bodies").EnumerateArray())
        {
            double N(string key) => b.GetProperty(key).GetDouble();
            string name = b.GetProperty("name").GetString()!, par = b.GetProperty("par").GetString()!;
            PlanBody? parent = par.Length > 0 ? made[par] : null;
            double i = N("i") * Deg, node = N("O") * Deg, arg = (N("w") - N("O")) * Deg;
            V3 p = new(Math.Cos(arg) * Math.Cos(node) - Math.Sin(arg) * Math.Sin(node) * Math.Cos(i), Math.Cos(arg) * Math.Sin(node) + Math.Sin(arg) * Math.Cos(node) * Math.Cos(i), Math.Sin(arg) * Math.Sin(i));
            V3 q = new(-Math.Sin(arg) * Math.Cos(node) - Math.Cos(arg) * Math.Sin(node) * Math.Cos(i), -Math.Sin(arg) * Math.Sin(node) + Math.Cos(arg) * Math.Cos(node) * Math.Cos(i), Math.Cos(arg) * Math.Sin(i));
            // The elements of a moon stand in the frame of the moon: that of its planet, but the ecliptic for the Moon.
            JsonElement m = b.GetProperty("M");
            if (parent != null)
                (p, q) = (Vec(m[0]) * p.X + Vec(m[1]) * p.Y + Vec(m[2]) * p.Z, Vec(m[0]) * q.X + Vec(m[1]) * q.Y + Vec(m[2]) * q.Z);
            var body = new PlanBody
            {
                Name = name, Mu = N("mu"), Radius = N("r"), EntryAlt = N("ei"), Giant = b.GetProperty("giant").GetBoolean(), Small = b.GetProperty("small").GetBoolean(), Craft = b.GetProperty("craft").GetBoolean(),
                Parent = parent, LowAlt = N("lo"), Sphere = N("soi"), Hill = N("hill"), Spin0 = N("spin0"), SpinRate = N("spin"), FacesParent = parent != null, AxisX = Vec(m[0]), AxisY = Vec(m[1]), AxisZ = Vec(m[2]),
                Orbit = new PlanEllipse(p, q, N("a"), N("e"), (N("L") - N("w")) * Deg, N("n") * Deg, N("speedMu")),
            };
            made[name] = body;
            bodies.Add(body);
        }
        return new PlanSystem("SUN", root.GetProperty("mu").GetDouble(), bodies);
    }
}

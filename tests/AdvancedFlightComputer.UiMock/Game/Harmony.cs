using System.Reflection;

// PlannerMap patches the stock UI with Harmony. There is none here, so nothing calls this.
namespace HarmonyLib;

public sealed class HarmonyMethod(Type type, string name)
{
    public override string ToString() => type + "." + name;
}

public sealed class Harmony
{
    public void Patch(MethodBase original, HarmonyMethod? prefix = null, HarmonyMethod? postfix = null) => throw new NotSupportedException();
}

using System;
using System.Collections.Generic;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// The pure rules of launch clamps (Core/LaunchClamps.cs): the declaration file's reader and when the clamps let the rocket go. No game types, so the
/// offline checks build them (--launch-clamps).
/// </summary>
internal static class LaunchClampRules
{
    public const string FileName = "AfcLaunchClamps.toml";

    /// <summary>The release waits for the engines to carry this much of the rocket's weight, or for their thrust to settle above it.</summary>
    internal const double ReleaseTwr = 1.1;

    /// <summary>Thrust that grew less than this share over <see cref="SettleS"/> has settled: a rocket that cannot reach <see cref="ReleaseTwr"/> goes once it is above its weight and spooled.</summary>
    internal const double SettleShare = 0.01;

    internal const double SettleS = 0.5;

    /// <summary>
    /// Reads [[launchClamp]] tables, each with one key: <c>part = "TemplateId"</c>, the full part that holds the craft down (a subpart's template is never one).
    /// A format line may lead; other tables are another reader's and are skipped.
    /// </summary>
    internal static void Parse(IReadOnlyList<string> lines, string source, HashSet<string> into, List<string> notes)
    {
        bool inClamp = false;
        bool anyTable = false;
        string? part = null;
        int entryLine = 0;
        void Flush()
        {
            if (inClamp)
            {
                if (string.IsNullOrWhiteSpace(part))
                    notes.Add($"{source}:{entryLine}: a [[launchClamp]] without a part is left out.");
                else
                    into.Add(part);
            }
            part = null;
        }
        for (int i = 0; i < lines.Count; i++)
        {
            string line = LandingSiteFile.StripComment(lines[i]).Trim();
            if (line.Length == 0)
                continue;
            if (line[0] == '[')
            {
                Flush();
                inClamp = line.Replace(" ", "").Replace("\t", "") == "[[launchClamp]]";
                anyTable = true;
                entryLine = i + 1;
                continue;
            }
            if (!LandingSiteFile.TrySplit(line, out string key, out string value, out _))
            {
                notes.Add($"{source}:{i + 1}: not a key = value line, ignored.");
                continue;
            }
            if (!anyTable && key == "format")
                continue;
            if (!inClamp)
                continue;
            if (key == "part")
                part = value;
            else
                notes.Add($"{source}:{i + 1}: unknown key '{key}' in [[launchClamp]], ignored.");
        }
        Flush();
    }

    /// <summary>
    /// Whether the engines carry the rocket now: thrust above <see cref="ReleaseTwr"/> times its weight, or above its weight and settled (grown less than
    /// <see cref="SettleShare"/> over <see cref="SettleS"/>). Pure, for the offline check.
    /// </summary>
    internal static bool ReleaseReady(double thrustN, double weightN, double thrustEarlierN, double earlierAgeS)
    {
        if (!(thrustN > weightN) || !(weightN > 0.0))
            return false;
        if (thrustN >= ReleaseTwr * weightN)
            return true;
        return earlierAgeS >= SettleS && double.IsFinite(thrustEarlierN) && thrustN - thrustEarlierN < SettleShare * thrustN;
    }
}

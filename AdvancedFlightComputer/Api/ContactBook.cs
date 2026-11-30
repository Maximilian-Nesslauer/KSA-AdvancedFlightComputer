using System;
using System.Runtime.CompilerServices;

namespace AdvancedFlightComputer.Api;

/// <summary>
/// What other mods have reported about each craft through <see cref="ExternalContact"/>: per kind, until when the report holds. Game-free, so the offline checks build it.
/// A report holds for the time its sender gave, at most <see cref="MaxValidForS"/>, and a sender that stops reporting lets it lapse. The table holds its keys weakly,
/// so a craft that is gone takes its reports with it.
/// </summary>
internal sealed class ContactBook<TKey> where TKey : class
{
    /// <summary>The longest a single report holds, s: a sender re-reports every frame, so a long hold only outlives a sender that died.</summary>
    public const double MaxValidForS = 5.0;

    /// <summary>The kinds the book knows (1 Held, 2 WaveOff, 3 Cradled: ExternalContact); a report of any other kind is refused.</summary>
    public const int MaxKind = 3;

    private sealed class Entry
    {
        // Per kind 1..MaxKind: when it was last reported and until when it holds. NaN for never.
        public readonly double[] At = [double.NaN, double.NaN, double.NaN, double.NaN];
        public readonly double[] Until = [double.NaN, double.NaN, double.NaN, double.NaN];
    }

    private readonly ConditionalWeakTable<TKey, Entry> _entries = new();
    private readonly object _gate = new();

    /// <summary>Records a report of <paramref name="kind"/> made at <paramref name="now"/>, holding for <paramref name="validForS"/>. False, and nothing recorded, for a null key, an unknown kind, or a time that is not a positive finite number.</summary>
    public bool Report(TKey? key, int kind, double now, double validForS)
    {
        if (key == null || kind < 1 || kind > MaxKind || !double.IsFinite(now) || !double.IsFinite(validForS) || !(validForS > 0.0))
            return false;
        lock (_gate)
        {
            Entry e = _entries.GetOrCreateValue(key);
            e.At[kind] = now;
            e.Until[kind] = now + Math.Min(validForS, MaxValidForS);
        }
        return true;
    }

    /// <summary>Whether a report of <paramref name="kind"/> holds at <paramref name="now"/>. A clock that went back past the report (a save load) ends it.</summary>
    public bool Holds(TKey? key, int kind, double now)
    {
        if (key == null || kind < 1 || kind > MaxKind)
            return false;
        lock (_gate)
        {
            if (!_entries.TryGetValue(key, out Entry? e))
                return false;
            double at = e.At[kind], until = e.Until[kind];
            return double.IsFinite(at) && now >= at - 1e-9 && now <= until;
        }
    }

    /// <summary>Forgets every report about <paramref name="key"/>.</summary>
    public void Clear(TKey? key)
    {
        if (key == null)
            return;
        lock (_gate)
            _entries.Remove(key);
    }

    /// <summary>Forgets every report of <paramref name="kind"/> about <paramref name="key"/>, so a report handled once is not handled again until it is made anew.</summary>
    public void Consume(TKey? key, int kind)
    {
        if (key == null || kind < 1 || kind > MaxKind)
            return;
        lock (_gate)
        {
            if (_entries.TryGetValue(key, out Entry? e))
                e.At[kind] = e.Until[kind] = double.NaN;
        }
    }
}

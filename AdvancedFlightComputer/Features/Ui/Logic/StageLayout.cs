using System;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>Where the buttons of a stage menu stand: in order from the left, onto a new row when one is full.</summary>
internal static class StageLayout
{
    /// <returns>The left top corner of each button, and the size of the menu.</returns>
    public static ((float X, float Y)[] At, float Width, float Height) Place(ReadOnlySpan<float> widths, float room, float height, float rowGap, bool centred)
    {
        var at = new (float X, float Y)[widths.Length];
        float x = 0f, y = 0f, widest = 0f;
        int row = 0;
        var ends = new float[widths.Length];
        for (int i = 0; i < widths.Length; i++)
        {
            if (x > 0f && x + widths[i] > room)
            {
                Array.Fill(ends, x, row, i - row);
                row = i;
                x = 0f;
                y += height + rowGap;
            }
            at[i] = (x, y);
            x += widths[i];
            widest = Math.Max(widest, x);
        }
        Array.Fill(ends, x, row, widths.Length - row);
        for (int i = 0; centred && i < at.Length; i++)
            at[i].X += (widest - ends[i]) * 0.5f;
        return (at, widest, widths.Length == 0 ? 0f : y + height);
    }
}

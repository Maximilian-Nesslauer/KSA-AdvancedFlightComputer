using System.IO.Compression;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text;
using ImGuiNET;

namespace AdvancedFlightComputer.UiMock;

/// <summary>Draws the triangles of ImGui without a graphics card and writes them as a PNG.</summary>
internal sealed unsafe class SoftwareImage(int width, int height)
{
    private readonly uint[] _pixels = new uint[width * height];
    private byte* _font;
    private int _fontW, _fontH;

    public void Draw(ImDrawDataPtr data, uint background)
    {
        Array.Fill(_pixels, background);
        ImGui.GetIO().Fonts.GetTexDataAsAlpha8(out _font, out _fontW, out _fontH);
        for (int n = 0; n < data.CmdListsCount; n++)
        {
            ImDrawListPtr list = data.CmdLists[n];
            for (int c = 0; c < list.CmdBuffer.Size; c++)
            {
                ImDrawCmdPtr cmd = list.CmdBuffer[c];
                int x0 = Math.Max(0, (int)cmd.ClipRect.X), y0 = Math.Max(0, (int)cmd.ClipRect.Y), x1 = Math.Min(width, (int)cmd.ClipRect.Z), y1 = Math.Min(height, (int)cmd.ClipRect.W);
                ImDrawVertPtr Vertex(uint k) => list.VtxBuffer[(int)(list.IdxBuffer[(int)(cmd.IdxOffset + k)] + cmd.VtxOffset)];
                for (uint i = 0; i < cmd.ElemCount; i += 3)
                    Triangle(Vertex(i), Vertex(i + 1), Vertex(i + 2), x0, y0, x1, y1);
            }
        }
    }

    private void Triangle(ImDrawVertPtr a, ImDrawVertPtr b, ImDrawVertPtr c, int x0, int y0, int x1, int y1)
    {
        Vector2 p = a.pos, q = b.pos, r = c.pos;
        float area = (q.X - p.X) * (r.Y - p.Y) - (q.Y - p.Y) * (r.X - p.X);
        if (area == 0f || !float.IsFinite(area))
            return;
        if (area < 0f)
        {
            (b, c, q, r, area) = (c, b, r, q, -area);
        }
        int left = Math.Max(x0, (int)MathF.Floor(MathF.Min(p.X, MathF.Min(q.X, r.X)))), right = Math.Min(x1 - 1, (int)MathF.Ceiling(MathF.Max(p.X, MathF.Max(q.X, r.X))));
        int top = Math.Max(y0, (int)MathF.Floor(MathF.Min(p.Y, MathF.Min(q.Y, r.Y)))), bottom = Math.Min(y1 - 1, (int)MathF.Ceiling(MathF.Max(p.Y, MathF.Max(q.Y, r.Y))));
        // A pixel on an edge belongs to one of the two triangles beside it.
        static bool Owns(Vector2 from, Vector2 to) => to.Y < from.Y || (to.Y == from.Y && to.X > from.X);
        bool own0 = Owns(q, r), own1 = Owns(r, p), own2 = Owns(p, q);
        Vector4 colorA = ImGui.ColorConvertU32ToFloat4(a.col), colorB = ImGui.ColorConvertU32ToFloat4(b.col), colorC = ImGui.ColorConvertU32ToFloat4(c.col);
        Vector2 uvA = a.uv, uvB = b.uv, uvC = c.uv;
        for (int y = top; y <= bottom; y++)
        {
            for (int x = left; x <= right; x++)
            {
                float fx = x + 0.5f, fy = y + 0.5f;
                float w0 = (r.X - q.X) * (fy - q.Y) - (r.Y - q.Y) * (fx - q.X), w1 = (p.X - r.X) * (fy - r.Y) - (p.Y - r.Y) * (fx - r.X), w2 = area - w0 - w1;
                if (w0 < 0f || w1 < 0f || w2 < 0f || (w0 == 0f && !own0) || (w1 == 0f && !own1) || (w2 == 0f && !own2))
                    continue;
                (w0, w1, w2) = (w0 / area, w1 / area, w2 / area);
                Vector4 color = colorA * w0 + colorB * w1 + colorC * w2;
                Blend(ref _pixels[y * width + x], color, color.W * Cover(uvA * w0 + uvB * w1 + uvC * w2));
            }
        }
    }

    // The font atlas, bilinear.
    private float Cover(Vector2 uv)
    {
        float x = uv.X * _fontW - 0.5f, y = uv.Y * _fontH - 0.5f;
        int i = (int)MathF.Floor(x), j = (int)MathF.Floor(y);
        (float s, float t) = (x - i, y - j);
        float At(int u, int v) => _font[Math.Clamp(v, 0, _fontH - 1) * _fontW + Math.Clamp(u, 0, _fontW - 1)] / 255f;
        return (At(i, j) * (1f - s) + At(i + 1, j) * s) * (1f - t) + (At(i, j + 1) * (1f - s) + At(i + 1, j + 1) * s) * t;
    }

    private static void Blend(ref uint pixel, Vector4 color, float alpha)
    {
        if (alpha <= 0f)
            return;
        uint old = pixel;
        uint Mix(float value, int shift) => (uint)Math.Clamp(value * 255f * alpha + (old >> shift & 255) * (1f - alpha) + 0.5f, 0f, 255f) << shift;
        pixel = 0xFF000000u | Mix(color.X, 0) | Mix(color.Y, 8) | Mix(color.Z, 16);
    }

    public void Save(string path)
    {
        if (Path.GetDirectoryName(Path.GetFullPath(path)) is { } folder)
            Directory.CreateDirectory(folder);
        using FileStream file = File.Create(path);
        file.Write(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 });
        Chunk(file, "IHDR", [.. BigEndian((uint)width), .. BigEndian((uint)height), 8, 6, 0, 0, 0]);
        var rows = new MemoryStream();
        using (var zip = new ZLibStream(rows, CompressionLevel.Fastest))
        {
            for (int y = 0; y < height; y++)
            {
                zip.WriteByte(0);
                zip.Write(MemoryMarshal.AsBytes(_pixels.AsSpan(y * width, width)));
            }
        }
        Chunk(file, "IDAT", rows.ToArray());
        Chunk(file, "IEND", Array.Empty<byte>());
    }

    private static void Chunk(Stream file, string type, byte[] data)
    {
        byte[] body = [.. Encoding.ASCII.GetBytes(type), .. data];
        uint crc = 0xFFFFFFFFu;
        foreach (byte b in body)
        {
            crc ^= b;
            for (int k = 0; k < 8; k++)
                crc = (crc & 1) != 0 ? 0xEDB88320u ^ crc >> 1 : crc >> 1;
        }
        file.Write(BigEndian((uint)data.Length));
        file.Write(body);
        file.Write(BigEndian(~crc));
    }

    private static byte[] BigEndian(uint v) => [(byte)(v >> 24), (byte)(v >> 16), (byte)(v >> 8), (byte)v];
}

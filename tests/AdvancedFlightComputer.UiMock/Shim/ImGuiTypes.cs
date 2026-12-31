using System.Runtime.InteropServices;
using System.Numerics;
using System.Text;
using Brutal.Numerics;
using N = ImGuiNET;

// The types of Brutal.ImGui that the linked sources use, over those of ImGui.NET. A member that is missing here is a compile error: add it with the one that ImGui.NET has.
namespace Brutal.ImGuiApi;

public readonly ref struct ImString(string text)
{
    public readonly string Text = text;

    public static implicit operator ImString(string s) => new(s);
    public static implicit operator ImString(ReadOnlySpan<char> s) => new(s.ToString());
    public static implicit operator ImString(ReadOnlySpan<byte> utf8) => new(Encoding.UTF8.GetString(utf8));
}

/// <summary>A colour as 0xAABBGGRR.</summary>
public struct ImColor8(uint value)
{
    public uint Value = value;

    public ImColor8(byte r, byte g, byte b, byte a = 255) : this((uint)(r | g << 8 | b << 16 | a << 24)) { }

    public readonly byte R => (byte)Value;
    public readonly byte G => (byte)(Value >> 8);
    public readonly byte B => (byte)(Value >> 16);
    public readonly byte A => (byte)(Value >> 24);

    public static implicit operator uint(ImColor8 c) => c.Value;
    public static implicit operator ImColor8(uint value) => new(value);
}

#region Enums

[Flags]
public enum ImDrawFlags
{
    None = 0,
    RoundCornersTopLeft = N.ImDrawFlags.RoundCornersTopLeft,
    RoundCornersTopRight = N.ImDrawFlags.RoundCornersTopRight,
    RoundCornersBottomLeft = N.ImDrawFlags.RoundCornersBottomLeft,
    RoundCornersBottomRight = N.ImDrawFlags.RoundCornersBottomRight,
    RoundCornersNone = N.ImDrawFlags.RoundCornersNone,
    RoundCornersTop = N.ImDrawFlags.RoundCornersTop,
    RoundCornersBottom = N.ImDrawFlags.RoundCornersBottom,
    RoundCornersLeft = N.ImDrawFlags.RoundCornersLeft,
    RoundCornersRight = N.ImDrawFlags.RoundCornersRight,
    RoundCornersAll = N.ImDrawFlags.RoundCornersAll,
}

[Flags]
public enum ImGuiHoveredFlags
{
    None = 0,
    ChildWindows = N.ImGuiHoveredFlags.ChildWindows,
    AllowWhenDisabled = N.ImGuiHoveredFlags.AllowWhenDisabled,
}

[Flags]
public enum ImGuiWindowFlags
{
    None = 0,
    NoTitleBar = N.ImGuiWindowFlags.NoTitleBar,
    NoResize = N.ImGuiWindowFlags.NoResize,
    NoMove = N.ImGuiWindowFlags.NoMove,
    NoScrollbar = N.ImGuiWindowFlags.NoScrollbar,
    NoScrollWithMouse = N.ImGuiWindowFlags.NoScrollWithMouse,
    NoCollapse = N.ImGuiWindowFlags.NoCollapse,
    NoBackground = N.ImGuiWindowFlags.NoBackground,
    NoSavedSettings = N.ImGuiWindowFlags.NoSavedSettings,
    AlwaysVerticalScrollbar = N.ImGuiWindowFlags.AlwaysVerticalScrollbar,
}

public enum ImGuiCond { None = 0, Always = N.ImGuiCond.Always, Appearing = N.ImGuiCond.Appearing }

public enum ImGuiSelectableFlags { None = 0 }

public enum ImGuiInputTextFlags { None = 0, CharsDecimal = N.ImGuiInputTextFlags.CharsDecimal }

public enum ImGuiMouseButton { Left, Right, Middle }

public enum ImGuiKey { None = 0, M = N.ImGuiKey.M, Escape = N.ImGuiKey.Escape, MouseWheelY = N.ImGuiKey.MouseWheelY }

public enum ImGuiCol
{
    Text = N.ImGuiCol.Text,
    Border = N.ImGuiCol.Border,
    PopupBg = N.ImGuiCol.PopupBg,
    ScrollbarBg = N.ImGuiCol.ScrollbarBg,
    ScrollbarGrab = N.ImGuiCol.ScrollbarGrab,
    ScrollbarGrabHovered = N.ImGuiCol.ScrollbarGrabHovered,
    ScrollbarGrabActive = N.ImGuiCol.ScrollbarGrabActive,
}

public enum ImGuiStyleVar
{
    Alpha = N.ImGuiStyleVar.Alpha,
    WindowPadding = N.ImGuiStyleVar.WindowPadding,
    WindowRounding = N.ImGuiStyleVar.WindowRounding,
    WindowBorderSize = N.ImGuiStyleVar.WindowBorderSize,
    WindowMinSize = N.ImGuiStyleVar.WindowMinSize,
    ItemSpacing = N.ImGuiStyleVar.ItemSpacing,
}

#endregion

#region Pointers

public struct ImGuiStylePtr
{
    private static N.ImGuiStylePtr S => N.ImGui.GetStyle();

    public readonly float Alpha => S.Alpha;
    public readonly float ScrollbarSize => S.ScrollbarSize;
    public readonly float2 ItemSpacing => S.ItemSpacing;
    public readonly float2 ItemInnerSpacing => S.ItemInnerSpacing;
    public readonly float2 WindowPadding => S.WindowPadding;
    public readonly float2 FramePadding => S.FramePadding;
}

public struct ImGuiIOPtr
{
    private static N.ImGuiIOPtr Io => N.ImGui.GetIO();

    public readonly bool WantCaptureMouse => Io.WantCaptureMouse;
    public readonly bool WantTextInput => Io.WantTextInput;
    public readonly bool KeyShift => Io.KeyShift;
    public readonly bool KeyCtrl => Io.KeyCtrl;
    public readonly bool KeyAlt => Io.KeyAlt;
    public readonly bool KeySuper => Io.KeySuper;
    public readonly float DeltaTime => Io.DeltaTime;
    public readonly float2 MousePos => Io.MousePos;
    public readonly float2 MouseDelta => Io.MouseDelta;

    public readonly float MouseWheel
    {
        get => Io.MouseWheel;
        set
        {
            N.ImGuiIOPtr io = Io;
            io.MouseWheel = value;
        }
    }
}

public struct ImGuiViewportPtr
{
    private static N.ImGuiViewportPtr V => N.ImGui.GetMainViewport();

    public readonly float2 Pos => V.Pos;
    public readonly float2 Size => V.Size;
    public readonly float2 WorkPos => V.WorkPos;
    public readonly float2 WorkSize => V.WorkSize;
}

public unsafe struct ImDrawListPtr(N.ImDrawListPtr list)
{
    private readonly N.ImDrawListPtr _list = list;

    public readonly void AddLine(float2 a, float2 b, ImColor8 color, float thickness = 1f) => _list.AddLine(a, b, color, thickness);
    public readonly void AddRect(float2 min, float2 max, ImColor8 color, float rounding = 0f, ImDrawFlags flags = 0, float thickness = 1f) => _list.AddRect(min, max, color, rounding, (N.ImDrawFlags)flags, thickness);
    public readonly void AddRectFilled(float2 min, float2 max, ImColor8 color, float rounding = 0f, ImDrawFlags flags = 0) => _list.AddRectFilled(min, max, color, rounding, (N.ImDrawFlags)flags);
    public readonly void AddRectFilledMultiColor(float2 min, float2 max, ImColor8 topLeft, ImColor8 topRight, ImColor8 bottomRight, ImColor8 bottomLeft) => _list.AddRectFilledMultiColor(min, max, topLeft, topRight, bottomRight, bottomLeft);
    public readonly void AddCircle(in float2 centre, float radius, ImColor8 color, int segments = 0, float thickness = 1f) => _list.AddCircle(centre, radius, color, segments, thickness);
    public readonly void AddCircleFilled(float2 centre, float radius, ImColor8 color, int segments = 0) => _list.AddCircleFilled(centre, radius, color, segments);
    public readonly void AddTriangle(float2 a, float2 b, float2 c, ImColor8 color, float thickness = 1f) => _list.AddTriangle(a, b, c, color, thickness);
    public readonly void AddTriangleFilled(float2 a, float2 b, float2 c, ImColor8 color) => _list.AddTriangleFilled(a, b, c, color);
    public readonly void AddQuad(float2 a, float2 b, float2 c, float2 d, ImColor8 color, float thickness = 1f) => _list.AddQuad(a, b, c, d, color, thickness);
    public readonly void AddQuadFilled(float2 a, float2 b, float2 c, float2 d, ImColor8 color) => _list.AddQuadFilled(a, b, c, d, color);
    public readonly void AddText(float2 at, ImColor8 color, ImString text) => _list.AddText(at, color, text.Text);
    public readonly void PushClipRect(float2 min, float2 max, bool intersectWithCurrent = false) => _list.PushClipRect(min, max, intersectWithCurrent);
    public readonly void PopClipRect() => _list.PopClipRect();

    public readonly void AddPolyline(ReadOnlySpan<float2> points, ImColor8 color, ImDrawFlags flags, float thickness)
    {
        if (!points.IsEmpty)
            _list.AddPolyline(ref First(points), points.Length, color, (N.ImDrawFlags)flags, thickness);
    }

    public readonly void AddConvexPolyFilled(ReadOnlySpan<float2> points, ImColor8 color)
    {
        if (!points.IsEmpty)
            _list.AddConvexPolyFilled(ref First(points), points.Length, color);
    }

    private static ref Vector2 First(ReadOnlySpan<float2> points) => ref MemoryMarshal.GetReference(MemoryMarshal.Cast<float2, Vector2>(points));
}

public readonly ref struct ImGuiDisabledScope
{
    public ImGuiDisabledScope(bool disabled = true) => N.ImGui.BeginDisabled(disabled);

    public void Dispose() => N.ImGui.EndDisabled();
}

#endregion

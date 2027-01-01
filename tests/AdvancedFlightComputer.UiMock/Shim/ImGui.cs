using Brutal.Numerics;
using N = ImGuiNET;

namespace Brutal.ImGuiApi
{
    /// <summary>The functions of Brutal.ImGui that the linked sources use, passed on to ImGui.NET.</summary>
    public static class ImGui
    {
        public static class Internal
        {
            // ImGui.NET does not export the flags of the item. ConsoleUi asks only whether it is disabled, and a disabled one is drawn fainter.
            public static int GetItemFlags() => N.ImGui.GetStyle().Alpha < 0.99f ? (int)ImGuiApi.Internal.ImGuiItemFlagsPrivate.Disabled : 0;
        }

        public static ImGuiStylePtr GetStyle() => default;
        public static ImGuiIOPtr GetIO() => default;
        public static ImGuiViewportPtr GetMainViewport() => default;
        public static ImDrawListPtr GetWindowDrawList() => new(N.ImGui.GetWindowDrawList());

        // Windows
        public static bool Begin(ImString name, ImGuiWindowFlags flags = 0) => N.ImGui.Begin(name.Text, (N.ImGuiWindowFlags)flags);
        public static void End() => N.ImGui.End();
        public static void SetNextWindowPos(float2 at, ImGuiCond cond = ImGuiCond.Always, float2 pivot = default) => N.ImGui.SetNextWindowPos(at, (N.ImGuiCond)cond, pivot);
        public static void SetNextWindowSize(float2 size, ImGuiCond cond = ImGuiCond.Always) => N.ImGui.SetNextWindowSize(size, (N.ImGuiCond)cond);
        public static float2 GetWindowPos() => N.ImGui.GetWindowPos();
        public static float2 GetWindowSize() => N.ImGui.GetWindowSize();
        public static float GetWindowHeight() => N.ImGui.GetWindowHeight();
        public static bool IsWindowHovered(ImGuiHoveredFlags flags = 0) => N.ImGui.IsWindowHovered((N.ImGuiHoveredFlags)flags);
        public static float GetScrollY() => N.ImGui.GetScrollY();
        public static float GetScrollMaxY() => N.ImGui.GetScrollMaxY();
        public static void SetScrollY(float y) => N.ImGui.SetScrollY(y);
        public static bool BeginTooltip() => N.ImGui.BeginTooltip();
        public static void EndTooltip() => N.ImGui.EndTooltip();

        // Style
        public static void PushStyleColor(ImGuiCol which, in float4 color) => N.ImGui.PushStyleColor((N.ImGuiCol)which, color);
        public static void PopStyleColor(int count = 1) => N.ImGui.PopStyleColor(count);
        public static void PushStyleVar(ImGuiStyleVar which, float value) => N.ImGui.PushStyleVar((N.ImGuiStyleVar)which, value);
        public static void PushStyleVar(ImGuiStyleVar which, float2 value) => N.ImGui.PushStyleVar((N.ImGuiStyleVar)which, value);
        public static void PopStyleVar(int count = 1) => N.ImGui.PopStyleVar(count);
        public static uint ColorConvertFloat4ToU32(in float4 color) => N.ImGui.ColorConvertFloat4ToU32(color);
        public static void PushID(ImString id) => N.ImGui.PushID(id.Text);
        public static void PopID() => N.ImGui.PopID();

        // Text
        public static float GetFontSize() => N.ImGui.GetFontSize();
        public static float GetTextLineHeight() => N.ImGui.GetTextLineHeight();
        public static float2 CalcTextSize(ImString text, bool hideAfterHash = false, float wrap = -1f) => N.ImGui.CalcTextSize(text.Text, hideAfterHash, wrap);
        public static void PushTextWrapPos(float x) => N.ImGui.PushTextWrapPos(x);
        public static void PopTextWrapPos() => N.ImGui.PopTextWrapPos();
        public static void Text(ImString text) => N.ImGui.TextUnformatted(text.Text);
        public static void TextWrapped(ImString format) => N.ImGui.TextWrapped(format.Text);
        public static void TextColored(in float4 color, ImString format) => N.ImGui.TextColored(color, format.Text);

        // Layout
        public static float GetCursorPosX() => N.ImGui.GetCursorPosX();
        public static void SetCursorPosX(float x) => N.ImGui.SetCursorPosX(x);
        public static float2 GetCursorScreenPos() => N.ImGui.GetCursorScreenPos();
        public static void SetCursorScreenPos(float2 at) => N.ImGui.SetCursorScreenPos(at);
        public static void Dummy(float2 size) => N.ImGui.Dummy(size);
        public static void Spacing() => N.ImGui.Spacing();
        public static void SameLine(float x = 0f, float spacing = -1f) => N.ImGui.SameLine(x, spacing);
        public static void SetNextItemWidth(float width) => N.ImGui.SetNextItemWidth(width);

        // Items
        public static bool InvisibleButton(ImString id, in float2 size) => N.ImGui.InvisibleButton(id.Text, size);
        public static bool Selectable(ImString label, bool selected = false, ImGuiSelectableFlags flags = 0, float2? size = null) => N.ImGui.Selectable(label.Text, selected, (N.ImGuiSelectableFlags)flags, size ?? default);
        public static bool InputDouble(ImString id, ref double value, double step, double stepFast, ImString format, ImGuiInputTextFlags flags = 0) => N.ImGui.InputDouble(id.Text, ref value, step, stepFast, format.Text, (N.ImGuiInputTextFlags)flags);
        public static bool IsItemActive() => N.ImGui.IsItemActive();
        public static int GetFrameCount() => N.ImGui.GetFrameCount();
        public static bool IsItemHovered(ImGuiHoveredFlags flags = 0) => N.ImGui.IsItemHovered((N.ImGuiHoveredFlags)flags);
        public static float2 GetItemRectMin() => N.ImGui.GetItemRectMin();
        public static float2 GetItemRectMax() => N.ImGui.GetItemRectMax();

        // Mouse and keys
        public static float2 GetMousePos() => N.ImGui.GetMousePos();
        public static bool IsMouseDown(ImGuiMouseButton button) => N.ImGui.IsMouseDown((N.ImGuiMouseButton)button);
        public static bool IsMouseClicked(ImGuiMouseButton button) => N.ImGui.IsMouseClicked((N.ImGuiMouseButton)button);
        public static bool IsMouseHoveringRect(in float2 min, in float2 max, bool clip = true) => N.ImGui.IsMouseHoveringRect(min, max, clip);
        public static bool IsKeyPressed(ImGuiKey key, bool repeat = true) => N.ImGui.IsKeyPressed((N.ImGuiKey)key, repeat);
        // Not in ImGui.NET. Without it the page can scroll with the picture under the wheel.
        public static void SetItemKeyOwner(ImGuiKey key) { }
    }
}

namespace Brutal.ImGuiApi.Internal
{
    public enum ImGuiItemFlagsPrivate { Disabled = 1 << 10 }
}

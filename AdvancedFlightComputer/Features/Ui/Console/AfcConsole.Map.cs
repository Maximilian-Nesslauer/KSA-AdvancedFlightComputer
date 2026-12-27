using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Canvas;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Ui.Console;

// The two windows of the mission planner over the map: the page of the open stage, fixed at the right, and the stages, floating at the top.
internal static partial class AfcConsole
{
    private const float MapSideShare = 0.2f, MapSideLeast = 380f, MapMargin = 12f;
    private const ImGuiWindowFlags Fixed = ImGuiWindowFlags.NoMove | ImGuiWindowFlags.NoResize | ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse;

    private static float2 _stageBar;
    private static bool _mapPageScrolls;

    private static void DrawMap(IGameViewport viewport)
    {
        // The skipped UI pass of the game would keep this up to date when its window moves.
        viewport.SetPosition(ImGui.GetMainViewport().Pos);
        float scale = ImGuiHelper.InterfaceScale, margin = MapMargin * scale, w = viewport.Width, h = viewport.Height;
        float2 origin = viewport.Position;
        float side = Math.Min(Math.Max(MapSideShare * w, MapSideLeast * scale), 0.5f * w);
        Action? commit = DrawMapPage(new float2(origin.X + w - side - margin, origin.Y + margin), new float2(side, h - 2f * margin));
        float bar = 0f;
        // The page can have closed the planner.
        if (PlannerMap.Active)
        {
            if (Planner.PlannerSession.Plan != null && Planner.PlannerSession.System != null)
                bar = DrawStageBar(origin, w, side + 2f * margin, margin);
            float top = origin.Y + margin * 2f + bar;
            var free = new ScreenRect(origin.X + margin * 2f, top, w - side - 6f * margin, origin.Y + h - margin * 2f - top);
            PlannerMapOverlay.Draw(viewport, in free, side + 2f * margin);
        }
        commit?.Invoke();
    }

    private static Action? DrawMapPage(float2 at, float2 size)
    {
        ImGui.SetNextWindowPos(at, ImGuiCond.Always);
        bool open = true;
        if (!ConsoleStyle.BeginWindow("AfcMissionMap".AsSpan(), "MISSION".AsSpan(), WindowSignature.AsSpan(), ref open, size, Fixed, ImGuiCond.Always, pinToMainViewport: false))
            return null;
        Action? clicked = null;
        try
        {
            if (!open)
            {
                PlannerMap.Close();
                ImGui.Dummy(float2.Zero);
                return null;
            }
            ConsoleUi.CardsBeside(at.X, at.X + size.X);
            ConsoleLayout layout = ConsoleStyle.CurrentLayout;
            CommitSpec commit = CommitSpec.None;
            ConsoleStyle.PushWidgetStyle();
            try
            {
                float pad = ConsoleStyle.ContentPaddingPx, left = layout.WindowPos.X, right = left + layout.WindowSize.X, border = ConsoleStyle.WindowBorderThicknessPx;
                (float x, float w, float lane) = ContentEdges(in layout);
                float y = layout.BodyPos.Y + pad;
                _paneMode = PaneMode.Full;
                float bottom = _footerGone ? layout.WindowPos.Y + layout.WindowSize.Y - pad : layout.FooterPos.Y - _answerH - pad * 0.5f;
                Body("AfcMissionPage", x, y, w + lane, Math.Max(0f, bottom - y), ImGuiWindowFlags.AlwaysVerticalScrollbar, () =>
                {
                    var ctx = new PageContext(Frame, DockLayout.PictureHeight(w, 0f, ImGuiHelper.InterfaceScale), FoldsOpen: false);
                    commit = CommsGate.Gate(TransferPage.DrawMission(in ctx), Frame.Subject);
                    _mapPageScrolls = ImGui.GetScrollMaxY() > 0.5f;
                    ConsoleUi.ScrollEdges();
                }, hideBar: !_mapPageScrolls, rows: true);

                _footerGone = commit.SaysNothing;
                float answerW = ConsoleFooter.Width(in layout);
                _answerH = _footerGone ? 0f : ConsoleFooter.AnswerHeight(commit, answerW);
                if (_answerH > 0f)
                {
                    float top = layout.FooterPos.Y - _answerH;
                    ImGui.GetWindowDrawList().AddRectFilled(new float2(left, top), new float2(right, layout.FooterPos.Y), ConsoleStyle.ApplyAlpha(ConsoleStyle.PanelRaisedU32));
                    ImGui.GetWindowDrawList().AddLine(new float2(left, top), new float2(right, top), ConsoleStyle.ApplyAlpha(ConsoleStyle.HairlineU32), border);
                    CommitSpec shown = commit;
                    Body("AfcMissionAnswer", layout.FooterPos.X + ConsoleStyle.FooterHorizontalPaddingPx, top, answerW, _answerH, ImGuiWindowFlags.NoScrollbar | ImGuiWindowFlags.NoScrollWithMouse,
                        () => ConsoleFooter.DrawAnswer(shown));
                }
            }
            finally
            {
                ConsoleStyle.PopWidgetStyle();
            }
            if (_footerGone)
            {
                ConsoleFooter.NoteNoFooter();
                return null;
            }
            ConsoleStyle.BeginFooter();
            try
            {
                clicked = ConsoleFooter.DrawCommit(commit);
            }
            finally
            {
                ConsoleStyle.EndFooter();
            }
        }
        finally
        {
            ConsoleUi.CardsFree();
            ConsoleStyle.EndWindow();
        }
        return clicked;
    }

    // Centred on the screen, as wide as its stages, and never under the page at the right.
    private static float DrawStageBar(float2 origin, float w, float side, float margin)
    {
        ConsoleStyle.EnsureInitialized();
        Stage[] stages = PlannerView.Stages();
        float room = Math.Max(200f, w - 2f * side - 2f * margin);
        float2 wanted = StageMenu.Measure(stages, room);
        // The bar grows and shrinks to its new size in a few frames.
        float k = _stageBar.X <= 0f ? 1f : 1f - MathF.Exp(-ImGui.GetIO().DeltaTime * 14f);
        _stageBar += (wanted - _stageBar) * k;
        if (MathF.Abs(_stageBar.X - wanted.X) < 0.5f && MathF.Abs(_stageBar.Y - wanted.Y) < 0.5f)
            _stageBar = wanted;
        var at = new float2(MathF.Round(origin.X + (w - _stageBar.X) * 0.5f), origin.Y + margin);
        ImGui.SetNextWindowPos(at, ImGuiCond.Always);
        ImGui.SetNextWindowSize(new float2(MathF.Ceiling(_stageBar.X), MathF.Ceiling(_stageBar.Y)), ImGuiCond.Always);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowPadding, float2.Zero);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowBorderSize, 0f);
        ImGui.PushStyleVar(ImGuiStyleVar.WindowMinSize, new float2(1f, 1f));
        ImGui.Begin("##AfcStageBar", Fixed | ImGuiWindowFlags.NoTitleBar | ImGuiWindowFlags.NoCollapse | ImGuiWindowFlags.NoBackground | ImGuiWindowFlags.NoSavedSettings);
        ImGui.PopStyleVar(3);
        try
        {
            int picked = StageMenu.DrawAt("AfcStageBar", stages, Planner.PlannerSession.Page, new float2(at.X + (_stageBar.X - wanted.X) * 0.5f, at.Y), room, centred: true, out _);
            PlannerView.Pick(picked, stages.Length - 1);
        }
        finally
        {
            ImGui.End();
        }
        return _stageBar.Y;
    }

    private static void DrawMapGuarded(IGameViewport viewport)
    {
        try
        {
            DrawMap(viewport);
            _drawFaults = 0;
        }
        catch (Exception ex)
        {
            LogHelper.WarnOnce("afc-mission-map:" + ex.GetType().Name, $"[AFC] Mission map draw failed: {ex}");
            // The stock UI is hidden meanwhile, so a map that can't draw must give it back.
            if (++_drawFaults >= MaxDrawFaults)
            {
                _drawFaults = 0;
                PlannerMap.Close();
            }
        }
    }
}

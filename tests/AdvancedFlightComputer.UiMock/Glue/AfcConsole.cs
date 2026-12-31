using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.Features.Ui.Logic;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

// By hand: the rest of AfcConsole that AfcConsole.Map.cs stands on, and the entry of the page. Everything that is drawn in the window comes from the linked sources.
namespace AdvancedFlightComputer.Features.Ui.Console
{
    internal sealed class ConsoleFrame
    {
        public Vehicle? Subject;
    }

    internal static partial class AfcConsole
    {
        private const string WindowSignature = "AFC";
        private const int MaxDrawFaults = 30;

        internal static readonly ConsoleFrame Frame = new();
        private static int _drawFaults;
        private static float _answerH;
        private static bool _footerGone;
        private static PaneMode _paneMode;

        /// <summary>One frame of the planner, as Draw in AfcConsole.cs does it while <see cref="PlannerMap"/> is on.</summary>
        internal static void DrawPlanner()
        {
            Frame.Subject = Program.ControlledVehicle;
            if (PlannerMap.Check() && Program.MainViewport is { } viewport)
                DrawMapGuarded(viewport);
        }

        internal static void Reset()
        {
            _stageBar = default;
            _footerGone = false;
            _answerH = 0f;
            _drawFaults = 0;
            ConsoleFooter.Reset();
        }

        /// <summary>The link to another page of the console, which is not here.</summary>
        public static void Navigate(string where) => System.Console.WriteLine("NAVIGATE: " + where);

        internal static void ShowPane(PaneSide side) { }

        // As in AfcConsole.Window.cs.
        private static (float X, float W, float Lane) ContentEdges(in ConsoleLayout layout)
        {
            float inset = ConsoleStyle.TitlebarHorizontalPaddingPx;
            float lane = ImGui.GetStyle().ScrollbarSize + ConsoleStyle.ScrollbarGutterPx;
            float w = Math.Max(0f, layout.BodySize.X - inset - lane - ConsoleStyle.WindowBorderThicknessPx);
            return (layout.BodyPos.X + inset, w, lane);
        }

        // As in AfcConsole.Window.cs. A page that throws leaves its stack in the terminal.
        private static void Body(string id, float x, float y, float w, float h, ImGuiWindowFlags flags, Action draw, bool hideBar = false, bool rows = false)
        {
            if (hideBar)
            {
                ImGui.PushStyleColor(ImGuiCol.ScrollbarBg, in ConsoleStyle.Transparent);
                ImGui.PushStyleColor(ImGuiCol.ScrollbarGrab, in ConsoleStyle.Transparent);
                ImGui.PushStyleColor(ImGuiCol.ScrollbarGrabHovered, in ConsoleStyle.Transparent);
                ImGui.PushStyleColor(ImGuiCol.ScrollbarGrabActive, in ConsoleStyle.Transparent);
            }
            ConsoleStyle.BeginBody(id.AsSpan(), new float2(x, y), new float2(w, Math.Max(1f, h)), flags);
            if (hideBar)
                ImGui.PopStyleColor(4);
            if (rows)
                ImGui.PushStyleVar(ImGuiStyleVar.ItemSpacing, new float2(ImGui.GetStyle().ItemSpacing.X, ConsoleUi.RowGapPx));
            try
            {
                draw();
            }
            catch (Exception ex)
            {
                LogHelper.WarnOnce($"{id}:{ex.GetType().Name}", $"[AFC] {id} failed: {ex}");
            }
            finally
            {
                ConsoleUi.EndSection();
                if (rows)
                    ImGui.PopStyleVar();
                ConsoleStyle.EndBody();
            }
        }
    }
}

namespace AdvancedFlightComputer.Features.Ui.Console.Pages
{
    internal readonly record struct PageContext(ConsoleFrame Frame, float PictureHeight, bool FoldsOpen, bool Flying = false)
    {
        public Vehicle Subject => Frame.Subject!;
        public float Width => ConsoleStyle.ContentAvailWidth();
        public void ToInputs() => AfcConsole.ShowPane(PaneSide.Inputs);
        public void ToPicture() => AfcConsole.ShowPane(PaneSide.Picture);
    }

    internal static class TransferPage
    {
        /// <summary>As in TransferPage.cs, without the VEHICLE row, which shows only with two craft in range.</summary>
        public static CommitSpec DrawMission(in PageContext ctx)
        {
            ConsoleUi.ClearPageWarning();
            return PlannerView.Draw(in ctx, ctx.Frame.Subject);
        }
    }

    internal static class PageKit
    {
        /// <summary>The verbs of a burn in the flight plan, as in PageContext.cs, without the RCS and the pointing check.</summary>
        public static CommitSpec FlyNextNode(Vehicle craft, string status)
        {
            Burn? next = craft.FlightComputer.BurnPlan.Burns.FirstOrDefault();
            CommitAction? delete = next != null ? new CommitAction(PlanVerbs.DeleteBurn, "", PageText.DeleteNodeTip, () => UiMock.Flight.Delete(craft), Ungated: true) : null;
            return new CommitSpec(PlanVerbs.FlyBurn, FlownBy.StockAuto, "", status, false, PageText.FlyStockTip, Act: () => UiMock.Flight.FlyBurn(craft), Owner: Owner.Stock, Secondary: delete);
        }
    }
}

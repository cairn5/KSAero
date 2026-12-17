using System.Globalization;
using Brutal.ImGuiApi;
using Brutal.Logging;
using KSA;

namespace KSAero;

/// <summary>
/// A debug window to drive the controlled vehicle's fins and flaps by hand, without
/// AdvancedFlightComputer. It shows only while the controlled vehicle has KSAero control surfaces.
/// </summary>
internal static class FinDebugWindow
{
    private static readonly List<Part> Fins = new();
    private static bool _failureLogged;
    private static float _all;

    // Pose and aero-wait statistics, refreshed once a second.
    private static double _windowStart = double.NaN;
    private static int _posesAtWindowStart;
    private static int _posesPerSecond;
    private static AeroWaitMeter.Window _lastWait = new();

    internal static void Draw(double dt)
    {
        try
        {
            DrawWindow();
        }
        catch (Exception ex)
        {
            if (!_failureLogged)
                DefaultCategory.Log.Warning($"[KSAero] Control surface window failed (logged once): {ex}");
            _failureLogged = true;
        }
    }

    private static void DrawWindow()
    {
        Vehicle? vehicle = Program.ControlledVehicle;
        if (vehicle == null || vehicle.IsDisposed)
            return;
        SurfaceActuators.CollectSurfaces(vehicle, Fins);
        if (Fins.Count == 0)
            return;

        UpdateStatistics(vehicle);

        bool open = ImGui.Begin("KSAero control surfaces", ImGuiWindowFlags.AlwaysAutoResize);
        try
        {
            if (!open)
                return;

            float min = 0f, max = 0f;
            foreach (Part surface in Fins)
            {
                SurfaceSpec spec = SurfaceActuators.SpecOf(surface)!;
                min = Math.Min(min, (float)spec.MinDeg);
                max = Math.Max(max, (float)spec.MaxDeg);
            }
            if (ImGui.SliderFloat("All surfaces", ref _all, min, max, "%.1f deg"))
            {
                foreach (Part fin in Fins)
                    SurfaceActuators.StateOf(fin).CommandDeg = _all;
            }
            if (ImGui.Button("Zero all"))
            {
                _all = 0f;
                foreach (Part fin in Fins)
                    SurfaceActuators.StateOf(fin).CommandDeg = 0f;
            }

            ImGui.Separator();
            for (int i = 0; i < Fins.Count; i++)
            {
                Part fin = Fins[i];
                SurfaceActuators.SurfaceState state = SurfaceActuators.StateOf(fin);
                SurfaceSpec finSpec = SurfaceActuators.SpecOf(fin)!;
                ImGui.PushID(i);
                float command = state.CommandDeg;
                if (ImGui.SliderFloat(Format("{0} {1}", finSpec.Kind, i + 1), ref command, (float)finSpec.MinDeg, (float)finSpec.MaxDeg, "%.1f deg"))
                    state.CommandDeg = command;
                ImGui.SameLine();
                ImGui.TextDisabled(Format("at {0,5:F1}  {1}{2}", state.CurrentDeg, fin.Template.DisplayName, state.Parked ? "  PARKED" : ""));
                ImGui.PopID();
            }

            ImGui.Separator();
            // Tunes every installed surface of a kind at once, starting from the first one's settings.
            SurfaceSpec[] finSpecs = SurfaceSpecs.All().Where(s => s.Kind == SurfaceKind.Fin).ToArray();
            SurfaceSpec[] flapSpecs = SurfaceSpecs.All().Where(s => s.Kind == SurfaceKind.Flap).ToArray();
            if (finSpecs.Length > 0)
            {
                float finMax = (float)finSpecs[0].MaxDeg, finRate = (float)finSpecs[0].RateDegS;
                if (ImGui.SliderFloat("Fin max deflection", ref finMax, 1f, 60f, "%.0f deg"))
                    foreach (SurfaceSpec s in finSpecs)
                        (s.MinDeg, s.MaxDeg) = (-finMax, finMax);
                if (ImGui.SliderFloat("Fin rate", ref finRate, 1f, 360f, "%.0f deg/s"))
                    foreach (SurfaceSpec s in finSpecs)
                        s.RateDegS = finRate;
            }
            if (flapSpecs.Length > 0)
            {
                float flapRate = (float)flapSpecs[0].RateDegS;
                if (ImGui.SliderFloat("Flap rate", ref flapRate, 1f, 360f, "%.0f deg/s"))
                    foreach (SurfaceSpec s in flapSpecs)
                        s.RateDegS = flapRate;
            }

            ImGui.Separator();
            ImGui.Text(Format("Surface poses {0}/s (panels turned in place, no re-mesh)", _posesPerSecond));
            if (vehicle.Parts?.Aerodynamics?.Mesh is { } mesh)
            {
                (int fins, int panels) = SurfaceAeroPanels.Describe(mesh);
                ImGui.Text(Format("Aero mesh: {0} surface panels on {1} surfaces, {2} panels in all",
                    panels, fins, mesh.SolidPanels.Length + mesh.SheetPanels.Length));
                if (fins > 0 && panels == 0)
                    ImGui.TextDisabled("No surface panels found: the surfaces will not change the aero.");
            }
            ImGui.Text(Format("Physics waiting on aero rebuilds: {0:F1} ms/s, longest {1:F1} ms",
                _lastWait.TotalMs, _lastWait.MaxMs));
        }
        finally
        {
            ImGui.End();
        }
    }

    private static void UpdateStatistics(Vehicle vehicle)
    {
        double now = Environment.TickCount64 / 1000.0;
        if (double.IsNaN(_windowStart))
        {
            _windowStart = now;
            _posesAtWindowStart = SurfaceActuators.PoseCount;
            return;
        }
        if (now - _windowStart < 1.0)
            return;
        double span = now - _windowStart;
        _posesPerSecond = (int)Math.Round((SurfaceActuators.PoseCount - _posesAtWindowStart) / span);
        _posesAtWindowStart = SurfaceActuators.PoseCount;
        _windowStart = now;
        if (vehicle.Parts is { } tree)
            _lastWait = AeroWaitMeter.Take(tree);
    }

    private static string Format(string format, params object[] args) => string.Format(CultureInfo.InvariantCulture, format, args);
}

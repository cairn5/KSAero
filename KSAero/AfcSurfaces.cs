using System.Reflection;
using Brutal.Logging;
using KSA;
using KSA.Aero;

namespace KSAero;

/// <summary>
/// Hands KSAero's control surfaces, the all-moving fins and the hinged flaps, to
/// AdvancedFlightComputer's control-surface registry
/// (AdvancedFlightComputer.Features.AeroControl.ControlSurfaces.Register), so its aero controller
/// can sweep them and fly them. Found by name and called by reflection, with KSA and .NET types
/// only: KSAero needs no reference to AFC's assembly, and loads and flies without it.
///
/// What AFC is given, per its contract:
///  - collect: the vehicle's surfaces, each its part, a name, its range and its rate, from its
///    <see cref="SurfaceSpec"/>. A flap's range runs from tucked against the hull (min) to straight
///    out (max), 0 being the half-out pose it is built and meshed in;
///  - deflection and command: the surface's reached angle, and its commanded one (<see cref="SurfaceActuators"/>);
///  - poser: for AFC's aero sweep, which flies a private copy of the vehicle's aero mesh off the
///    main thread. Read on the main thread, the surface's moving boxes at rest and its hinge (a fin's
///    span axis through its origin, a flap's root edge along the hull); on the sweep's thread, its
///    panels picked out of that mesh (<see cref="FinPanelSet.Select"/>) and turned in place about
///    that hinge (<see cref="FinPanelSet.Pose"/>), as <see cref="SurfaceAeroPanels"/> turns them in
///    the live mesh. The registry has no slot for geometry as such: the hinge reaches AFC through the
///    poser, whose sweep tables are what its allocator and attitude controller fly by. The private
///    mesh is gathered with the surfaces at rest, as every mesh is.
/// </summary>
internal static class AfcSurfaces
{
    private const string RegistryType = "AdvancedFlightComputer.Features.AeroControl.ControlSurfaces";
    private const string ProviderName = "KSAero";

    /// <summary>Registers the surfaces with AFC if it is loaded. Called once all mods have loaded.</summary>
    internal static void TryRegister()
    {
        MethodInfo? register = FindRegister("Register");
        if (register == null)
        {
            DefaultCategory.Log.Info("[KSAero] AdvancedFlightComputer is not loaded: nothing drives the fins and flaps but the KSAero debug window.");
            return;
        }
        try
        {
            Func<Vehicle, IReadOnlyList<(Part Part, string Name, double MinDeg, double MaxDeg, double RateDegS)>> collect = Collect;
            Func<Part, double> deflection = surface => SurfaceActuators.StateOf(surface).CurrentDeg;
            Action<Part, double> command = (surface, deg) => SurfaceActuators.StateOf(surface).CommandDeg = (float)deg;
            Func<Vehicle, Part, Func<Aerodynamics, Action<double>?>?> poser = Poser;
            register.Invoke(null, [ProviderName, collect, deflection, command, poser]);
            // The park (SurfaceSpec.ParkBelowPa): AFC leaves a held surface out of its allocation. An AFC without RegisterHold only finds it does not move.
            Func<Part, double> held = surface => SurfaceActuators.StateOf(surface).Parked && SurfaceActuators.SpecOf(surface) is { } spec ? spec.ParkDeg : double.NaN;
            MethodInfo? hold = FindRegister("RegisterHold");
            hold?.Invoke(null, [ProviderName, held]);
            DefaultCategory.Log.Info("[KSAero] Fins and flaps registered with AdvancedFlightComputer's aero controller"
                + (hold != null ? ", parks included." : "; this AFC has no RegisterHold, so it is not told of parked surfaces."));
        }
        catch (Exception e)
        {
            DefaultCategory.Log.Warning($"[KSAero] Could not register the fins and flaps with AdvancedFlightComputer: {e.InnerException?.Message ?? e.Message}");
        }
    }

    private static MethodInfo? FindRegister(string name)
    {
        foreach (Assembly assembly in AppDomain.CurrentDomain.GetAssemblies())
        {
            Type? registry = assembly.GetType(RegistryType, throwOnError: false);
            MethodInfo? method = registry?.GetMethod(name, BindingFlags.Public | BindingFlags.Static);
            if (method != null)
                return method;
        }
        return null;
    }

    private static IReadOnlyList<(Part Part, string Name, double MinDeg, double MaxDeg, double RateDegS)> Collect(Vehicle vehicle)
    {
        var parts = new List<Part>();
        SurfaceActuators.CollectSurfaces(vehicle, parts);
        var surfaces = new List<(Part, string, double, double, double)>(parts.Count);
        for (int i = 0; i < parts.Count; i++)
        {
            if (SurfaceActuators.SpecOf(parts[i]) is not { } spec)
                continue;
            surfaces.Add((parts[i], $"{parts[i].DisplayName} #{i + 1}", spec.MinDeg, spec.MaxDeg, spec.RateDegS));
        }
        return surfaces;
    }

    /// <summary>Main thread: the surface's moving boxes and hinge now. The binder and the pose action then touch only the mesh they are given.</summary>
    private static Func<Aerodynamics, Action<double>?>? Poser(Vehicle vehicle, Part surface)
    {
        List<SurfaceAeroPanels.MovingBox> boxes = SurfaceAeroPanels.MovingBoxes(surface);
        if (boxes.Count == 0)
            return null;
        return aerodynamics =>
        {
            AeroMesh? mesh = aerodynamics?.Mesh;
            if (mesh == null)
                return null;
            var sets = new List<(FinPanelSet Panels, SurfaceAeroPanels.MovingBox Box)>(boxes.Count);
            foreach (SurfaceAeroPanels.MovingBox box in boxes)
            {
                FinPanelSet panels = FinPanelSet.Select(mesh.Surface, box.Center, box.Rotation, box.HalfExtents, mesh.PanelWidth);
                if (panels.PanelCount > 0)
                    sets.Add((panels, box));
            }
            if (sets.Count == 0)
                return null;
            return deg =>
            {
                AeroSurfaceFlow? flow = aerodynamics!.GetSurfaceFlow();
                foreach ((FinPanelSet panels, SurfaceAeroPanels.MovingBox box) in sets)
                    panels.Pose(mesh.Surface, flow, box.Hinge, box.VehicleTurn(deg));
            };
        };
    }
}

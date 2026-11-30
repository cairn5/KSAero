using Brutal.Logging;
using HarmonyLib;
using KSA;
using StarMap.API;

namespace KSAero;

/// <summary>
/// KSAero adds control surfaces for KSA's stock aerodynamics, all-moving fins and hinged flaps: parts
/// in KSAeroParts.xml, moved by <see cref="SurfaceActuators"/>. Stock aero builds its mesh from part
/// colliders, so a moved surface is flown as it is posed. Other parts mods' surfaces are moved the
/// same way when they declare them in a KSAeroSurfaces.xml of their own (<see cref="SurfaceCatalog"/>).
/// </summary>
[StarMapMod]
public sealed class Mod
{
    private const string TestedGameVersion = "v2026.11.16.5901";
    private const string HarmonyId = "ksaero";

    /// <summary>The KSAero control-surface debug window (FinDebugWindow). Off: AdvancedFlightComputer flies the fins and flaps; set true to drive them by hand.</summary>
    internal const bool ShowFinDebugWindow = false;

    private static Harmony? _harmony;

    [StarMapAllModsLoaded]
    public void OnFullyLoaded()
    {
        string gameVersion = VersionInfo.Current.VersionString;
        if (gameVersion != TestedGameVersion)
            DefaultCategory.Log.Warning($"[KSAero] Tested against {TestedGameVersion}, current is {gameVersion}.");

        // Which subparts are surfaces: KSAero's own and any other mod's, from each mod's KSAeroSurfaces.xml.
        try
        {
            SurfaceCatalog.LoadFromMods();
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAero] Could not read the mods' {SurfaceCatalog.FileName} files, no surfaces will move: {ex}");
        }

        var harmony = new Harmony(HarmonyId);
        try
        {
            Patch(harmony);
            _harmony = harmony;
            DefaultCategory.Log.Info("[KSAero] Loaded: all-moving fins and hinged flaps.");
            // Every mod is loaded by now, so AFC's control-surface registry is there to find if AFC is installed.
            AfcSurfaces.TryRegister();
        }
        catch (Exception ex)
        {
            harmony.UnpatchAll(HarmonyId);
            DefaultCategory.Log.Warning($"[KSAero] Patching failed, fins and flaps will not move: {ex}");
        }
    }

    internal static void Patch(Harmony harmony)
    {
        harmony.Patch(
            AccessTools.Method(typeof(PartTree), nameof(PartTree.FlushDirtyDerived)),
            prefix: new HarmonyMethod(typeof(SurfaceActuators), nameof(SurfaceActuators.Update)));
        harmony.Patch(
            AccessTools.Method(typeof(KSA.Aero.AeroMeshSource), nameof(KSA.Aero.AeroMeshSource.Gather)),
            prefix: new HarmonyMethod(typeof(SurfaceAeroPanels), nameof(SurfaceAeroPanels.GatherPrefix)),
            postfix: new HarmonyMethod(typeof(SurfaceAeroPanels), nameof(SurfaceAeroPanels.GatherPostfix)));
        // A vehicle with surfaces is meshed finer (SurfaceMeshing): Gather marks its shape set, the build meshes a marked one at SurfaceMeshing.PanelsAcross.
        harmony.Patch(
            AccessTools.Method(typeof(KSA.Aero.AeroMeshSource), nameof(KSA.Aero.AeroMeshSource.Gather)),
            postfix: new HarmonyMethod(typeof(SurfaceMeshing), nameof(SurfaceMeshing.GatherPostfix)));
        harmony.Patch(
            AccessTools.Method(typeof(KSA.Aero.AeroAssembly), nameof(KSA.Aero.AeroAssembly.Build)),
            prefix: new HarmonyMethod(typeof(SurfaceMeshing), nameof(SurfaceMeshing.BuildPrefix)));
        harmony.Patch(
            AccessTools.Method(typeof(PartTree), nameof(PartTree.AwaitAerodynamics)),
            prefix: new HarmonyMethod(typeof(AeroWaitMeter), nameof(AeroWaitMeter.Prefix)),
            postfix: new HarmonyMethod(typeof(AeroWaitMeter), nameof(AeroWaitMeter.Postfix)));
    }

    [StarMapAfterGui]
    public void DrawGui(double dt)
    {
        if (ShowFinDebugWindow && _harmony != null)
            FinDebugWindow.Draw(dt);
    }

    [StarMapUnload]
    public void Unload()
    {
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        DefaultCategory.Log.Info("[KSAero] Unloaded.");
    }
}

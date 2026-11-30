using System.Runtime.CompilerServices;
using KSA;
using KSA.Aero;

namespace KSAero;

/// <summary>
/// A finer aero mesh for vehicles that carry KSAero surfaces.
///
/// WHY. Stock meshes the whole vehicle at one panel width, the main body's section over
/// <see cref="AeroPanelSizing.PanelsAcrossSection"/> (8), and loses about half a panel round every
/// edge of a sheet. A flap a few panels wide keeps half its area or less: KSAStarship's aft flaps
/// keep 49-63% on an 8-10 m hull. The panel width is one number for the whole mesh, so a fin or flap
/// cannot be meshed finer alone; the vehicle that carries one is meshed at <see cref="PanelsAcross"/>
/// instead, with room for the panels that costs. Vehicles without surfaces are meshed as stock meshes them.
///
/// HOW. <see cref="AeroMeshSource.Gather"/> is the only step that sees the vehicle, and its shape set is
/// what the build gets: its postfix marks the shape set of a vehicle with surfaces, and a prefix on
/// <see cref="AeroAssembly.Build"/> (on the build's worker) swaps the settings for a marked one. A
/// rebuild starts from the previous mesh's width, already the finer one.
/// </summary>
public static class SurfaceMeshing
{
    /// <summary>Panels across the main section for a vehicle with surfaces (stock 8).</summary>
    public const float PanelsAcross = 32f;

    /// <summary>The panel cap at <see cref="PanelsAcross"/>: stock's 1500 scaled with the panel count, (32/8)^2.</summary>
    public const int MaxPanels = 24000;

    private static readonly ConditionalWeakTable<AeroShapeSet, object> Marked = new();

    /// <summary>Stock's settings with the panel width and cap for a vehicle with surfaces.</summary>
    public static AeroBodySettings Settings(float panelsAcross)
    {
        var stock = new AeroBodySettings();
        if (panelsAcross <= stock.Sizing.PanelsAcrossSection)
            return stock;
        float scale = panelsAcross / stock.Sizing.PanelsAcrossSection;
        return stock with
        {
            Sizing = stock.Sizing with
            {
                PanelsAcrossSection = panelsAcross,
                MaxPanelCount = Math.Max(stock.Sizing.MaxPanelCount, (int)(stock.Sizing.MaxPanelCount * scale * scale)),
            },
        };
    }

    /// <summary>Gather postfix: marks the shape set of a vehicle that carries a surface.</summary>
    internal static void GatherPostfix(PartTree tree, AeroMeshSource __result)
    {
        if (__result?.Shapes == null)
            return;
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
            if (SurfaceActuators.IsSurface(parts[i]))
            {
                Marked.AddOrUpdate(__result.Shapes, Marked);
                return;
            }
    }

    /// <summary>Build prefix: a marked shape set is meshed at <see cref="PanelsAcross"/>.</summary>
    internal static void BuildPrefix(AeroShapeSet all, ref AeroBodySettings settings)
    {
        if (all != null && Marked.TryGetValue(all, out _))
            settings = Settings(PanelsAcross);
    }
}

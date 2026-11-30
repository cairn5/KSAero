using System.Numerics;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;
using KSA.Aero;

namespace KSAero;

/// <summary>
/// Keeps stock aero in step with the control surfaces without re-meshing the vehicle.
///
/// Every aero mesh is built with the surfaces at rest: <see cref="AeroMeshSource.Gather"/>, which
/// reads the collider poses for every build (flight and editor), is wrapped so the surfaces sit at
/// rest while it runs. The source hash therefore never changes with deflection, and a surface moving
/// never triggers a rebuild.
///
/// After <see cref="PartTree.AwaitAerodynamics"/> hands a physics step its mesh, each surface's sheet
/// panels in that mesh are turned about its hinge to the surface's current angle
/// (<see cref="FinPanelSet"/>), if they are not there already. That is on the vehicle's own solver
/// thread, before the step computes its loads; the main thread only changes the angles between solves.
/// </summary>
internal static class SurfaceAeroPanels
{
    private sealed class Entry(Part surface, FinPanelSet panels, MovingBox box)
    {
        public readonly Part Surface = surface;
        public readonly FinPanelSet Panels = panels;
        public readonly MovingBox Box = box;
        public double PosedDeg;
    }

    private sealed class MeshSurfaces(Entry[] entries)
    {
        public readonly Entry[] Entries = entries;
    }

    private static readonly ConditionalWeakTable<AeroMesh, MeshSurfaces> Maps = new();

    [ThreadStatic] private static List<Part>? _scratch;

    /// <summary>Surfaces and surface panels found in a mesh, for the debug window.</summary>
    internal static (int Surfaces, int Panels) Describe(AeroMesh mesh)
    {
        if (!Maps.TryGetValue(mesh, out MeshSurfaces? map))
            return (0, 0);
        int panels = 0;
        var surfaces = new HashSet<Part>();
        foreach (Entry entry in map.Entries)
        {
            panels += entry.Panels.PanelCount;
            surfaces.Add(entry.Surface);
        }
        return (surfaces.Count, panels);
    }

    // ---- Gather at rest ----

    internal static void GatherPrefix(PartTree tree, out List<Part>? __state)
    {
        __state = null;
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            Part part = parts[i];
            if (!SurfaceActuators.IsSurface(part) || SurfaceActuators.StateOf(part).AppliedDeg == 0.0)
                continue;
            SurfaceActuators.PoseMoving(part, 0.0);
            (__state ??= new List<Part>()).Add(part);
        }
    }

    internal static void GatherPostfix(List<Part>? __state)
    {
        if (__state == null)
            return;
        foreach (Part surface in __state)
            SurfaceActuators.PoseMoving(surface, SurfaceActuators.StateOf(surface).AppliedDeg);
    }

    // ---- Pose the mesh ----

    internal static void Apply(PartTree tree, Aerodynamics? aerodynamics)
    {
        AeroMesh? mesh = aerodynamics?.Mesh;
        if (mesh == null || mesh.Surface.Sheets.Count == 0)
            return;

        if (!Maps.TryGetValue(mesh, out MeshSurfaces? map))
        {
            // Built once per mesh, empty for a vehicle without surfaces, so the usual cost is one lookup.
            MeshSurfaces built = Build(tree, mesh);
            map = Maps.GetValue(mesh, _ => built);
        }
        if (map.Entries.Length == 0)
            return;

        lock (map)
        {
            AeroSurfaceFlow? flow = null;
            bool fetched = false;
            foreach (Entry entry in map.Entries)
            {
                double deg = SurfaceActuators.StateOf(entry.Surface).AppliedDeg;
                if (deg == entry.PosedDeg || entry.Panels.PanelCount == 0)
                    continue;
                if (!fetched)
                {
                    flow = aerodynamics!.GetSurfaceFlow();
                    fetched = true;
                }
                entry.Panels.Pose(mesh.Surface, flow, entry.Box.Hinge, entry.Box.VehicleTurn(deg));
                entry.PosedDeg = deg;
            }
        }
    }

    /// <summary>
    /// One moving subpart's box collider at rest, in the vehicle frame, with the surface's hinge: what
    /// a mesh's surface panels are picked by (<see cref="FinPanelSet.Select"/>) and turned about.
    /// <see cref="Hinge"/> is the hinge pivot in the vehicle frame; the axis is the spec's, in the
    /// surface part's frame, which <see cref="Part2Vehicle"/> takes to the vehicle frame.
    /// </summary>
    internal readonly record struct MovingBox(Vector3 Center, Quaternion Rotation, Vector3 HalfExtents, Vector3 Hinge, doubleQuat Part2Vehicle, SurfaceSpec Spec)
    {
        /// <summary>The surface's turn about its hinge axis, as a rotation of vehicle-frame vectors: into the part's frame, turn, back out.</summary>
        public Quaternion VehicleTurn(double deg) => SurfaceAeroPanels.VehicleTurn(Part2Vehicle, Spec, deg);
    }

    /// <summary>The surface's moving boxes at rest, as Gather sees them (it holds the surfaces at rest). Reads the parts: main thread, or the solver thread between solves.</summary>
    internal static List<MovingBox> MovingBoxes(Part surface)
    {
        var boxes = new List<MovingBox>();
        SurfaceSpec? spec = SurfaceActuators.SpecOf(surface);
        if (spec == null)
            return boxes;
        doubleQuat part2Vehicle = surface.Asmb2VehicleAsmb;
        // A part the editor has scaled scales its subparts' offsets about its origin; the colliders
        // already carry the scale in their own size and offset.
        double3 partScale = surface.Scale;
        double3 hinge = spec.PivotInVehicle(surface.PositionVehicleAsmb, part2Vehicle, partScale);
        ReadOnlySpan<Part> subParts = surface.SubParts;
        for (int i = 0; i < subParts.Length; i++)
        {
            Part moving = subParts[i];
            if (!SurfaceActuators.IsMoving(moving))
                continue;
            Span<ColliderModule> colliders = moving.Modules.Get<ColliderModule>();
            for (int j = 0; j < colliders.Length; j++)
            {
                if (colliders[j].ShapeTemplate is not BoxColliderTemplate box)
                    continue;
                ColliderModule collider = colliders[j];

                // The subpart's rest pose in the vehicle frame, as Gather would see it at rest.
                doubleQuat movingRot = doubleQuat.Concatenate(moving.Asmb2ParentAsmbSafe, part2Vehicle);
                double3 movingPos = surface.PositionVehicleAsmb + SurfaceSpec.Scaled(moving.PositionParentAsmbSafe, partScale).Transform(part2Vehicle);
                double3 boxCenter = movingPos + collider.PositionPartAsmb.Transform(movingRot);
                doubleQuat boxRot = doubleQuat.Concatenate(collider.Collider2PartAsmb, movingRot);
                double scale = collider.Scale;
                var half = new Vector3(
                    (float)(0.5 * (double)box.LengthX * scale),
                    (float)(0.5 * (double)box.LengthY * scale),
                    (float)(0.5 * (double)box.LengthZ * scale));
                boxes.Add(new MovingBox(boxCenter.ToBepu(), Quaternion.Normalize(boxRot.ToBepu()), half, hinge.ToBepu(), part2Vehicle, spec));
            }
        }
        return boxes;
    }

    internal static Quaternion VehicleTurn(doubleQuat part2Vehicle, SurfaceSpec spec, double deg) =>
        Quaternion.Normalize(spec.VehicleTurn(part2Vehicle, deg).ToBepu());

    private static MeshSurfaces Build(PartTree tree, AeroMesh mesh)
    {
        List<Part> surfaces = _scratch ??= new List<Part>();
        surfaces.Clear();
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            if (SurfaceActuators.IsSurface(parts[i]))
                surfaces.Add(parts[i]);
        }
        if (surfaces.Count == 0)
            return new MeshSurfaces(Array.Empty<Entry>());

        var entries = new List<Entry>(surfaces.Count);
        foreach (Part surface in surfaces)
        {
            foreach (MovingBox box in MovingBoxes(surface))
            {
                FinPanelSet panels = FinPanelSet.Select(mesh.Surface, box.Center, box.Rotation, box.HalfExtents, mesh.PanelWidth);
                entries.Add(new Entry(surface, panels, box));
            }
        }
        surfaces.Clear();
        return new MeshSurfaces(entries.ToArray());
    }
}

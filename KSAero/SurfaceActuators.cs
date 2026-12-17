using System.Runtime.CompilerServices;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace KSAero;

/// <summary>
/// Drives KSAero's control surfaces in KSAeroParts.xml: the all-moving fins and the hinged flaps. A
/// surface is one part whose moving pieces are subparts; they turn about the hinge its
/// <see cref="SurfaceSpec"/> gives (a fin about part X through the origin, its span axis; a flap
/// about part Z through the origin, its root edge along the hull), the way a
/// <see cref="KeyframeAnimationModule"/> poses a subpart with its supplemental rotation.
///
/// It runs on the main thread at the start of <see cref="PartTree.FlushDirtyDerived"/>, once a
/// frame: after the frame has waited for the vehicle solver and before it starts the next solve, so
/// it never moves a surface while a physics step reads it. It moves the subparts' models and
/// colliders only; the aero mesh is not rebuilt; <see cref="SurfaceAeroPanels"/> turns the surface's
/// panels in the existing mesh instead.
/// </summary>
internal static class SurfaceActuators
{
    /// <summary>Applied angles are rounded to this, so a surface holding still is not re-posed.</summary>
    private const double QuantumDeg = 0.1;

    /// <summary>Surface poses applied, for the debug window.</summary>
    internal static int PoseCount;

    private static readonly ConditionalWeakTable<Part, SurfaceState> States = new();
    private static double _lastSimSeconds = double.NaN;

    internal sealed class SurfaceState
    {
        /// <summary>Commanded deflection, degrees.</summary>
        public float CommandDeg;

        /// <summary>Deflection the actuator has reached, degrees.</summary>
        public double CurrentDeg;

        /// <summary>Deflection the surface is posed at, a multiple of <see cref="QuantumDeg"/>.</summary>
        public double AppliedDeg;

        /// <summary>Held at its spec's park, whatever it is commanded: the dynamic pressure is under the park's, in air thick enough for it, tail first (<see cref="SurfaceSpec.ParkedAt"/>).</summary>
        public bool Parked;
    }

    internal static SurfaceState StateOf(Part surface) => States.GetValue(surface, static _ => new SurfaceState());

    /// <summary>Whether a part is a moving subpart of a surface.</summary>
    internal static bool IsMoving(Part part) => part.IsSubPart && SurfaceSpecs.ByMovingSubpart.ContainsKey(part.Template.Id);

    /// <summary>A surface part's spec, or null if the part is not a surface.</summary>
    internal static SurfaceSpec? SpecOf(Part part)
    {
        if (part.IsSubPart)
            return null;
        ReadOnlySpan<Part> subParts = part.SubParts;
        for (int i = 0; i < subParts.Length; i++)
        {
            if (SurfaceSpecs.Of(subParts[i].Template.Id) is { } spec)
                return spec;
        }
        return null;
    }

    internal static bool IsSurface(Part part) => SpecOf(part) != null;

    /// <summary>The control surfaces on a vehicle, fins and flaps, in part order.</summary>
    internal static void CollectSurfaces(Vehicle vehicle, List<Part> into)
    {
        into.Clear();
        PartTree? tree = vehicle.Parts;
        if (tree == null || tree.IsDisposed)
            return;
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            if (IsSurface(parts[i]))
                into.Add(parts[i]);
        }
    }

    private static readonly List<Part> Scratch = new();

    /// <summary>Harmony prefix on <see cref="PartTree.FlushDirtyDerived"/>.</summary>
    internal static void Update()
    {
        double now = Universe.GetElapsedSeconds();
        double dt = double.IsNaN(_lastSimSeconds) ? 0.0 : Math.Clamp(now - _lastSimSeconds, 0.0, 1.0);
        _lastSimSeconds = now;

        if (Universe.CurrentSystem == null)
            return;

        foreach (Vehicle vehicle in Universe.CurrentSystem.All.OfType<Vehicle>())
        {
            if (vehicle.IsDisposed)
                continue;
            CollectSurfaces(vehicle, Scratch);
            (double Q, double Density, double AoADeg)? air = null;
            bool? lit = null;
            for (int i = 0; i < Scratch.Count; i++)
            {
                if (SpecOf(Scratch[i]) is { Parks: true } parks)
                {
                    air ??= Air(vehicle);
                    if (parks.ParkOnlyLit)
                        lit ??= AnyEngineLit(vehicle);
                }
                Step(vehicle, Scratch[i], dt, air ?? (double.NaN, double.NaN, double.NaN), lit ?? true);
            }
        }
        Scratch.Clear();
    }

    /// <summary>The vehicle's dynamic pressure, Pa, as AFC measures it (its air velocity and density), the air's density, kg/m^3, and the angle of attack, degrees from nose first (<see cref="SurfaceSpec.AoADeg"/>); NaN where the game cannot say.</summary>
    private static (double Q, double Density, double AoADeg) Air(Vehicle vehicle)
    {
        try
        {
            float3 air = PhysicsStates.ComputeAirVelocityBody(vehicle.BubbleOrigin, vehicle.KinematicStates, vehicle.PhysicsEnvironment);
            double v2 = (double)air.X * air.X + (double)air.Y * air.Y + (double)air.Z * air.Z;
            double density = vehicle.PhysicsEnvironment.AtmosphericDensity;
            return (0.5 * density * v2, density, SurfaceSpec.AoADeg(double3.Unpack(in air)));
        }
        catch (Exception)
        {
            return (double.NaN, double.NaN, double.NaN);
        }
    }

    /// <summary>Whether any rocket on the vehicle burns now (its throttle above zero), as AFC's console reads it.</summary>
    private static bool AnyEngineLit(Vehicle vehicle)
    {
        try
        {
            PartTree? tree = vehicle.Parts;
            if (tree?.States == null || !ModuleStateful<Rocket, RocketState, EmptyStruct, EmptyStruct>.TryGetFrom(tree.States, out var list) || list == null)
                return false;
            ReadOnlySpan<RocketState> rockets = list.States;
            foreach (EngineController engine in tree.Modules.Get<EngineController>())
                foreach (Rocket rocket in engine.Rockets)
                    if ((uint)rocket.StatesIdx < (uint)rockets.Length && rockets[rocket.StatesIdx].Throttle > 0f)
                        return true;
            return false;
        }
        catch (Exception)
        {
            return false;
        }
    }

    private static void Step(Vehicle vehicle, Part surface, double dt, (double Q, double Density, double AoADeg) air, bool lit)
    {
        SurfaceSpec? spec = SpecOf(surface);
        if (spec == null)
            return;
        SurfaceState state = StateOf(surface);
        bool parked = spec.ParkedAt(state.Parked, air.Q, air.Density, air.AoADeg, lit);
        if (parked != state.Parked)
        {
            state.Parked = parked;
            DefaultCategory.Log.Info(parked
                ? $"[KSAero] '{vehicle.Id}': {surface.DisplayName} parked at {spec.ParkDeg:F1} deg, the dynamic pressure {air.Q / 1000.0:F2} kPa under its {spec.ParkBelowPa / 1000.0:F1} kPa, in air of {air.Density:G3} kg/m^3, {air.AoADeg:F0} deg from nose first."
                : $"[KSAero] '{vehicle.Id}': {surface.DisplayName} unparked, the dynamic pressure {air.Q / 1000.0:F2} kPa, in air of {air.Density:G3} kg/m^3, {air.AoADeg:F0} deg from nose first.");
        }
        state.CurrentDeg = spec.Step(state.CurrentDeg, parked ? spec.ParkDeg : state.CommandDeg, dt);

        double applied = Math.Round(state.CurrentDeg / QuantumDeg) * QuantumDeg;
        if (applied == state.AppliedDeg)
            return;
        state.AppliedDeg = applied;
        Pose(surface, applied);
    }

    private static void Pose(Part surface, double deflectionDeg)
    {
        PoseMoving(surface, deflectionDeg);
        surface.UpdateBounds();
        Span<ColliderModule> colliders = surface.SubtreeModules.Get<ColliderModule>();
        for (int i = 0; i < colliders.Length; i++)
            colliders[i].NeedsColliderUpdate = true;
        PoseCount++;
    }

    /// <summary>
    /// Sets the moving subparts' transforms only, as <see cref="KeyframeAnimationModule"/> does with
    /// its supplemental rotation: turned about the spec's hinge from their rest pose. Also used to
    /// hold the surfaces at rest while an aero mesh is gathered.
    /// </summary>
    internal static void PoseMoving(Part surface, double deflectionDeg)
    {
        SurfaceSpec? spec = SpecOf(surface);
        if (spec == null)
            return;
        doubleQuat turn = spec.Turn(deflectionDeg);
        ReadOnlySpan<Part> subParts = surface.SubParts;
        for (int i = 0; i < subParts.Length; i++)
        {
            Part moving = subParts[i];
            if (!SurfaceSpecs.ByMovingSubpart.ContainsKey(moving.Template.Id))
                continue;
            moving.PositionParentAsmb = spec.TurnPoint(moving.PositionParentAsmbSafe, turn);
            moving.Asmb2ParentAsmb = doubleQuat.Concatenate(moving.Asmb2ParentAsmbSafe, turn);
        }
    }
}

using Brutal.Numerics;
using KSA;

namespace KSAero;

public enum SurfaceKind
{
    /// <summary>An all-moving fin: the blade turns about its own span axis, part X, through the part origin.</summary>
    Fin,

    /// <summary>
    /// A hinged flap, Starship style: the flap folds about a hinge line at its root, along the hull,
    /// which is part Z through the part origin. Tucked against the hull at one end of travel, straight
    /// out from it at the other.
    /// </summary>
    Flap,
}

/// <summary>
/// One kind of KSAero control surface: how its moving subparts turn (a hinge axis through a pivot,
/// both in the part's frame), how far and how fast. Deflection is in degrees from the pose the part
/// is built in, which is the pose every aero mesh is gathered at: 0 is "at rest" to stock aero and
/// to AdvancedFlightComputer alike. A positive deflection turns the subparts right-handed about the
/// axis.
///
/// Only maths: the offline tests link it directly. Vectors are turned with KSA's own
/// <c>Double3Ex.Transform</c>, which the fins have always been posed with.
/// </summary>
public sealed class SurfaceSpec
{
    public SurfaceSpec(SurfaceKind kind, double3 axisPart, double3 pivotPart, double minDeg, double maxDeg, double rateDegS, double restFoldDeg = 0.0)
    {
        Kind = kind;
        AxisPart = double3.Normalize(axisPart);
        PivotPart = pivotPart;
        MinDeg = minDeg;
        MaxDeg = maxDeg;
        RateDegS = rateDegS;
        RestFoldDeg = restFoldDeg;
    }

    public SurfaceKind Kind { get; }

    /// <summary>The hinge axis, a unit vector in the part's frame.</summary>
    public double3 AxisPart { get; }

    /// <summary>A point on the hinge axis, in the part's frame.</summary>
    public double3 PivotPart { get; }

    /// <summary>Deflection limits, degrees from rest. Settable so the debug window can tune them.</summary>
    public double MinDeg { get; set; }

    public double MaxDeg { get; set; }

    /// <summary>Actuator slew rate, degrees per second.</summary>
    public double RateDegS { get; set; }

    /// <summary>
    /// A flap's fold angle at rest, degrees out from tucked (0 tucked flat against the hull, 90 straight
    /// out from it). Zero for a fin. <see cref="FoldDeg"/> converts.
    /// </summary>
    public double RestFoldDeg { get; }

    /// <summary>A flap's fold angle at a deflection: tucked at <see cref="MinDeg"/>, furthest out at <see cref="MaxDeg"/>.</summary>
    public double FoldDeg(double deflectionDeg) => RestFoldDeg + deflectionDeg;

    /// <summary>The turn from rest at a deflection, as a rotation of part-frame vectors about the hinge axis.</summary>
    public doubleQuat Turn(double deflectionDeg) => doubleQuat.CreateFromAxisAngle(AxisPart, deflectionDeg * Math.PI / 180.0);

    /// <summary>A point given at rest in the part's frame, turned about the hinge (through the pivot) by a turn from <see cref="Turn"/>.</summary>
    public double3 TurnPoint(double3 restPart, doubleQuat turn) => PivotPart + (restPart - PivotPart).Transform(turn);

    /// <summary>
    /// The turn at a deflection as a rotation of vehicle-frame vectors, for a surface part whose frame
    /// <paramref name="part2Vehicle"/> takes to the vehicle's: into the part's frame, turn, back out.
    /// </summary>
    public doubleQuat VehicleTurn(doubleQuat part2Vehicle, double deflectionDeg) =>
        doubleQuat.Concatenate(doubleQuat.Concatenate(doubleQuat.Inverse(part2Vehicle), Turn(deflectionDeg)), part2Vehicle);

    /// <summary>
    /// The hinge pivot in the vehicle frame, for a surface part at <paramref name="partPosVehicle"/>
    /// scaled by <paramref name="partScale"/> (the editor's scale tool: a part's subparts and its
    /// pivot are scaled about its origin).
    /// </summary>
    public double3 PivotInVehicle(double3 partPosVehicle, doubleQuat part2Vehicle, double3 partScale) =>
        partPosVehicle + Scaled(PivotPart, partScale).Transform(part2Vehicle);

    /// <summary>A part-frame offset scaled with its part, axis by axis.</summary>
    public static double3 Scaled(double3 offset, double3 scale) => new(offset.X * scale.X, offset.Y * scale.Y, offset.Z * scale.Z);

    /// <summary>One actuator step: towards the command, clamped to the range, at most the rate times <paramref name="dt"/> seconds.</summary>
    public double Step(double currentDeg, double commandDeg, double dt)
    {
        double target = Math.Clamp(commandDeg, MinDeg, MaxDeg);
        double maxStep = RateDegS * dt;
        return currentDeg + Math.Clamp(target - currentDeg, -maxStep, maxStep);
    }

    /// <summary>A flap whose fold runs from tucked (0) to <paramref name="foldRangeDeg"/>, built at <paramref name="restFoldDeg"/>.</summary>
    public static SurfaceSpec Flap(double foldRangeDeg, double restFoldDeg, double rateDegS) =>
        new(SurfaceKind.Flap, double3.UnitZ, double3.Zero, -restFoldDeg, foldRangeDeg - restFoldDeg, rateDegS, restFoldDeg);
}

/// <summary>
/// The settings of every KSAero control surface, keyed by the template ids of the subparts that
/// move. Only subparts with one of these ids are turned, and a part with one is a control surface.
/// All are KSAero's own, so no stock part is ever taken for one. A subpart that is only the look of
/// a surface (a scaled stock mesh, whose scale would scale a collider on it) turns with it.
///
/// Mods cannot add XML module types, so these live here rather than in KSAeroParts.xml.
/// </summary>
public static class SurfaceSpecs
{
    /// <summary>The all-moving fins: +/-45 deg about the span at 30 deg/s. Shared by every fin size.</summary>
    public static readonly SurfaceSpec Fin = new(SurfaceKind.Fin, double3.UnitX, double3.Zero, -45.0, 45.0, 30.0);

    /// <summary>
    /// The flaps. Starship's flaps sweep about a quarter turn, from folded flat against the leeward
    /// hull to standing straight out, and fly the belly flop partly out, differential for roll and
    /// yaw and fore/aft for pitch. So the travel is 90 deg and the slew 30 deg/s, a full sweep in 3 s,
    /// as the flight videos look; SpaceX publish neither figure, so these are estimates.
    ///
    /// The flap is built (rest, 0 deflection) 60 deg out, so the controller works either side of
    /// it: -60 tucked, +30 straight out. Not half out at 45: the aero mesh is gathered at rest and
    /// only turned after, and stock meshes less of a sheet the nearer it leans to the hull. Offline
    /// (AeroCheck in KSAero.Tests) a 4 m flap at 45 deg on a 9 or 10 m hull is not meshed at all, and
    /// at 60 deg keeps half its area or more.
    /// </summary>
    public const double FlapFoldRangeDeg = 90.0, FlapRestFoldDeg = 60.0, FlapRateDegS = 30.0;

    /// <summary>The 10 m flap (10 m chord, 5 m span), for the aft pair of a 9 m class hull.</summary>
    public static readonly SurfaceSpec Flap10m = SurfaceSpec.Flap(FlapFoldRangeDeg, FlapRestFoldDeg, FlapRateDegS);

    /// <summary>The 7 m flap (7 m chord, 4 m span), for the forward pair.</summary>
    public static readonly SurfaceSpec Flap7m = SurfaceSpec.Flap(FlapFoldRangeDeg, FlapRestFoldDeg, FlapRateDegS);

    public static readonly IReadOnlyDictionary<string, SurfaceSpec> ByMovingSubpart = new Dictionary<string, SurfaceSpec>(StringComparer.Ordinal)
    {
        ["KSAero_Subpart_FinBlade1m"] = Fin,
        ["KSAero_Subpart_FinBlade2m"] = Fin,
        ["KSAero_Subpart_FinBlade3m"] = Fin,
        ["KSAero_Subpart_FinBladeLook3m"] = Fin,
        ["KSAero_Subpart_Flap10m"] = Flap10m,
        ["KSAero_Subpart_FlapLook10m"] = Flap10m,
        ["KSAero_Subpart_Flap7m"] = Flap7m,
        ["KSAero_Subpart_FlapLook7m"] = Flap7m,
    };

    public static SurfaceSpec? Of(string subpartTemplateId) =>
        ByMovingSubpart.TryGetValue(subpartTemplateId, out SurfaceSpec? spec) ? spec : null;
}

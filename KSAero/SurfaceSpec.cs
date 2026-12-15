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

    /// <summary>
    /// The dynamic pressure, Pa, below which the surface is PARKED at <see cref="ParkDeg"/> whatever it is commanded
    /// (KSAeroSurfaces.xml's ParkBelowKPa): a grid fin zeroed so it lands on a tower's arms as the catch pin it is, a flap
    /// folded in for a landing. NaN, the default: never parked. It leaves the park once the pressure is back over
    /// <see cref="UnparkShare"/> of it, so it does not chatter at the line.
    /// </summary>
    public double ParkBelowPa { get; init; } = double.NaN;

    /// <summary>The deflection a parked surface is held at, degrees from rest (a flap's ParkFoldDeg less its rest fold).</summary>
    public double ParkDeg { get; init; }

    /// <summary>
    /// The park is entered only with an engine lit (ParkOnlyLit="true"): a landing burn, never a glide or a belly flop. Starship's belly flop falls at
    /// 1.35-1.47 kPa (2026-12-12 17:29) and an orbital entry starts in no air at all, so a park on the pressure alone would fold the flaps mid-flop
    /// or through the top of an entry. Once in, it holds without the engine: a catch that cuts the engine keeps its surfaces parked.
    /// </summary>
    public bool ParkOnlyLit { get; init; }

    /// <summary>
    /// The air density, kg/m^3, the park needs (ParkMinDensity), whatever the pressure: a landing's slow flight in thick air, not fast flight in thin.
    /// Without it an ascent or a deorbit burn, its engine lit in next to no air, parked Starship's flaps, and they stayed folded through an entry up to
    /// the unpark pressure while the RCS held the pitch alone (2026-12-13 to 12-15: 6-7 t of propellant below 1 kPa, against 1.3 t).
    /// </summary>
    public double ParkMinDensity { get; init; } = DefaultParkMinDensity;

    /// <summary>The default <see cref="ParkMinDensity"/>, kg/m^3: Earth's air at about 12 km. A landing in thinner air (Mars) needs its own.</summary>
    public const double DefaultParkMinDensity = 0.3;

    /// <summary>
    /// The least angle of attack, degrees from nose first (0) to tail first (180), the park is entered at (ParkMinAoADeg): the tail-first hemisphere by
    /// default, so a landing parks and a liftoff, as lit and as slow in air as thick, does not: the surfaces stay out through the ascent (the user, 2026-12-15).
    /// </summary>
    public double ParkMinAoADeg { get; init; } = DefaultParkMinAoADeg;

    /// <summary>The default <see cref="ParkMinAoADeg"/>: anything tail first of broadside.</summary>
    public const double DefaultParkMinAoADeg = 90.0;

    /// <summary>A parked surface stays parked until the angle of attack is this far under <see cref="ParkMinAoADeg"/>, degrees.</summary>
    public const double ParkAoAMarginDeg = 10.0;

    /// <summary>The airspeed under which the angle of attack says nothing, m/s: a hover's or a catch's last drift goes any way.</summary>
    public const double AoAMinSpeedMS = 10.0;

    /// <summary>
    /// The angle of attack, degrees from nose first, of a craft whose nose is body +X, from its velocity through the air in body axes, m/s; NaN, not
    /// known, under <see cref="AoAMinSpeedMS"/>.
    /// </summary>
    public static double AoADeg(double3 airVelocityBody)
    {
        double speed = airVelocityBody.Length();
        return speed >= AoAMinSpeedMS ? Math.Acos(Math.Clamp(airVelocityBody.X / speed, -1.0, 1.0)) * 180.0 / Math.PI : double.NaN;
    }

    /// <summary>A parked surface stays parked down to this share of <see cref="ParkMinDensity"/>, so it does not chatter at the line.</summary>
    public const double ThinAirShare = 0.8;

    /// <summary>A parked surface leaves the park only above this share of <see cref="ParkBelowPa"/>.</summary>
    public const double UnparkShare = 1.25;

    /// <summary>Whether the surface has a park.</summary>
    public bool Parks => double.IsFinite(ParkBelowPa) && ParkBelowPa > 0.0;

    /// <summary>
    /// Whether the surface is parked at a dynamic pressure, Pa, an air density, kg/m^3, and an angle of attack, degrees from nose first (<see cref="AoADeg"/>),
    /// from whether it was: in under <see cref="ParkBelowPa"/> in air of <see cref="ParkMinDensity"/> or more at <see cref="ParkMinAoADeg"/> or more (with an
    /// engine lit, for <see cref="ParkOnlyLit"/>); out over <see cref="UnparkShare"/> of the pressure, under <see cref="ThinAirShare"/> of the density or
    /// <see cref="ParkAoAMarginDeg"/> under the angle. What is unknown changes nothing.
    /// </summary>
    public bool ParkedAt(bool wasParked, double qPa, double density, double aoaDeg, bool lit = true)
    {
        if (!Parks)
            return false;
        if (!double.IsFinite(qPa) || !double.IsFinite(density))
            return wasParked;
        return wasParked
            ? qPa < ParkBelowPa * UnparkShare && density >= ParkMinDensity * ThinAirShare && !(aoaDeg < ParkMinAoADeg - ParkAoAMarginDeg)
            : qPa < ParkBelowPa && density >= ParkMinDensity && aoaDeg >= ParkMinAoADeg && (lit || !ParkOnlyLit);
    }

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
/// The control surfaces KSAero moves, keyed by the template ids of the subparts that move. Only
/// subparts with one of these ids are turned, and a part with one is a control surface. A subpart
/// that is only the look of a surface (a scaled stock mesh, whose scale would scale a collider on it)
/// turns with it.
///
/// Mods cannot add XML module types, so surfaces are declared in a file of KSAero's own,
/// KSAeroSurfaces.xml, which any mod may ship in its folder: KSAero's own fins and flaps are listed
/// in its own, and another parts mod lists its surfaces in its own, with no change to KSAero.
/// <see cref="SurfaceCatalog"/> reads them all once every mod has loaded and installs them here.
/// The defaults below are what a surface gets when its entry leaves a setting out.
/// </summary>
public static class SurfaceSpecs
{
    /// <summary>Fin defaults: +/-45 deg about the span (part X through the origin) at 30 deg/s.</summary>
    public const double FinMaxDeg = 45.0, FinRateDegS = 30.0;

    /// <summary>
    /// Flap defaults. Starship's flaps sweep about a quarter turn, from folded flat against the
    /// leeward hull to standing straight out, and fly the belly flop partly out, differential for
    /// roll and yaw and fore/aft for pitch. So the travel is 90 deg and the slew 30 deg/s, a full
    /// sweep in 3 s, as the flight videos look; SpaceX publish neither figure, so these are estimates.
    ///
    /// The flap is built (rest, 0 deflection) 60 deg out, so the controller works either side of
    /// it: -60 tucked, +30 straight out. Not half out at 45: the aero mesh is gathered at rest and
    /// only turned after, and stock meshes less of a sheet the nearer it leans to the hull. Offline
    /// (AeroCheck in KSAero.Tests) a 4 m flap at 45 deg on a 9 or 10 m hull is not meshed at all, and
    /// at 60 deg keeps half its area or more.
    /// </summary>
    public const double FlapFoldRangeDeg = 90.0, FlapRestFoldDeg = 60.0, FlapRateDegS = 30.0;

    /// <summary>A fin with these settings: it turns about part X through the part origin.</summary>
    public static SurfaceSpec Fin(double maxDeg = FinMaxDeg, double rateDegS = FinRateDegS) =>
        new(SurfaceKind.Fin, double3.UnitX, double3.Zero, -maxDeg, maxDeg, rateDegS);

    private static volatile IReadOnlyDictionary<string, SurfaceSpec> _byMovingSubpart =
        new Dictionary<string, SurfaceSpec>(StringComparer.Ordinal);

    /// <summary>Every surface's spec by moving subpart id, as <see cref="Install"/> last set them. Read from any thread.</summary>
    public static IReadOnlyDictionary<string, SurfaceSpec> ByMovingSubpart => _byMovingSubpart;

    /// <summary>Replaces the surfaces KSAero knows. Called once, as the game finishes loading (or by the offline tests).</summary>
    public static void Install(IReadOnlyDictionary<string, SurfaceSpec> surfaces) =>
        _byMovingSubpart = new Dictionary<string, SurfaceSpec>(surfaces, StringComparer.Ordinal);

    public static SurfaceSpec? Of(string subpartTemplateId) =>
        _byMovingSubpart.TryGetValue(subpartTemplateId, out SurfaceSpec? spec) ? spec : null;

    /// <summary>The distinct specs installed, each once however many subparts share it.</summary>
    public static IEnumerable<SurfaceSpec> All() => _byMovingSubpart.Values.Distinct();
}

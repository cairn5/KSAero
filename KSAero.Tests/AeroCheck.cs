using System.Globalization;
using System.Numerics;
using System.Xml.Linq;
using BepuUtilities.Memory;
using Brutal.Numerics;
using KSA;
using KSA.Aero;
using KSAero;

/// <summary>
/// Offline, against meshes built by KSA's own <see cref="AeroAssembly"/>: a 9 m belly-flop hull with
/// a forward pair of 7 m flaps and an aft pair of 10 m flaps, mounted as the editor would seat them.
/// Checks that each flap's panels are found in the mesh (<see cref="FinPanelSet.Select"/>), and that
/// turning them in place (<see cref="FinPanelSet.Pose"/>, with the vehicle-frame hinge turn
/// SurfaceAeroPanels uses) moves the loads the way a belly flop is steered: out is more drag, aft out
/// pitches one way and forward out the other, one side out rolls. Also compares the turned panels with
/// a full re-mesh at the same fold.
/// </summary>
internal static class AeroCheck
{
    // Vehicle frame: hull axis along +Y (nose up +Y), belly -Z, leeward +Z. The air, belly first,
    // flows from -Z to +Z past the hull.
    private const float HullRadius = 4.5f, HullHalfLength = 25f, FlapStation = 15f;
    private static readonly Vector3 Flow = Vector3.UnitZ;
    private const float Mach = 2.0f, Gamma = 1.4f;

    private sealed record Flap(string Name, SurfaceSpec Spec, double3 MountPos, doubleQuat Part2Vehicle, double3 RestCenter, doubleQuat RestRot, Vector3 RestHalf, double Scale = 1.0)
    {
        /// <summary>The collider box's half extents, scaled with the part as the collider scales itself.</summary>
        public Vector3 Half => RestHalf * (float)Scale;

        public Vector3 Hinge => Spec.PivotInVehicle(MountPos, Part2Vehicle, new double3(Scale, Scale, Scale)).ToBepu();

        /// <summary>The flap's collider box at a deflection, in the vehicle frame, as the part pose would put it.</summary>
        public (Vector3 Center, Quaternion Rotation) BoxAt(double deg)
        {
            doubleQuat turn = Spec.Turn(deg);
            double3 center = MountPos + (Spec.TurnPoint(RestCenter, turn) * Scale).Transform(Part2Vehicle);
            doubleQuat rot = doubleQuat.Concatenate(doubleQuat.Concatenate(RestRot, turn), Part2Vehicle);
            return (center.ToBepu(), Quaternion.Normalize(rot.ToBepu()));
        }
    }

    /// <summary>
    /// How much of each flap stock meshes, a pair of them on hulls either side of 9 m: the panel width
    /// follows the hull, and stock drops about half a panel around a sheet's edges, more near the hull.
    /// </summary>
    private static void Coverage(XDocument xml, Action<bool, string> check)
    {
        // 8-10 m hulls at full size; and a 6 m hull, the largest stock makes (a 3 m tank at the
        // editor's 2x), with the flaps scaled to it.
        foreach ((float radius, double scale) in new[] { (4.0f, 1.0), (4.5f, 1.0), (5.0f, 1.0), (3.0f, 0.67), (3.0f, 1.0) })
            foreach (string size in new[] { "10m", "7m" })
            {
                List<Flap> flaps = Pair(xml, size, radius, -FlapStation * radius / HullRadius, scale);
                using Built built = Build(flaps, _ => 0.0, radius);
                (Vector3 c, Quaternion q) = flaps[0].BoxAt(0.0);
                int n = FinPanelSet.Select(built.Mesh.Surface, c, q, flaps[0].Half, built.Mesh.PanelWidth).PanelCount;
                double area = 4.0 * flaps[0].Half.X * flaps[0].Half.Y;
                double kept = n * built.Mesh.PanelWidth * built.Mesh.PanelWidth / area;
                Console.WriteLine(FormattableString.Invariant($"aero: {size} flap x{scale} on a {2 * radius} m hull: {n} panels of {built.Mesh.PanelWidth:F2} m, about {100 * kept:F0}% of its {area:F0} m2"));
                check(n >= 4 && kept >= 0.3, FormattableString.Invariant($"aero: {size} flap x{scale} on a {2 * radius} m hull keeps at least 4 panels and 30% of its area in the mesh"));
            }
    }

    /// <summary>
    /// KSAStarship's flaps, from that mod's generated asset XML when it is checked out beside this
    /// repo (or at KSASTARSHIP_ASSETS): each flap's box, as a mirror pair on 8-10 m hulls, meshed by
    /// stock. Their boxes ride on an unposed subpart, so the rest pose is the box's own.
    /// </summary>
    internal static void StarshipCoverage(Action<bool, string> check, float across = 8f)
    {
        string path = Environment.GetEnvironmentVariable("KSASTARSHIP_ASSETS")
            ?? Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "KSAStarship", "mod", "KSAStarshipAssets.xml"));
        if (!File.Exists(path))
        {
            Console.WriteLine($"aero: KSAStarship's assets not found at {path} (set KSASTARSHIP_ASSETS); its flaps not meshed");
            return;
        }
        XElement root = XDocument.Load(path).Root!;
        double Attr(XElement? e, string name) => e?.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;
        double3 Vec(XElement? e) => new(Attr(e, "X"), Attr(e, "Y"), Attr(e, "Z"));
        foreach (string id in SurfaceSpecs.ByMovingSubpart.Keys.Where(k => k.StartsWith("KSAStarship_", StringComparison.Ordinal)))
        {
            XElement? sub = root.Elements("SubPart").SingleOrDefault(e => (string?)e.Attribute("Id") == id);
            check(sub != null, $"aero: KSAStarship surface subpart {id} is defined in its XML");
            XElement? box = sub?.Descendants("Box").SingleOrDefault();
            check(box != null, $"aero: {id} has one box collider");
            if (box == null)
                continue;
            double3 center = Vec(box.Element("LocationAsmb"));
            doubleQuat rot = QuaternionEx.CreateFromXyzRadians(Vec(box.Element("Collider2Asmb")));
            var half = new Vector3((float)(0.5 * Attr(box.Element("LengthX"), "M")), (float)(0.5 * Attr(box.Element("LengthY"), "M")), (float)(0.5 * Attr(box.Element("LengthZ"), "M")));
            SurfaceSpec spec = SurfaceSpecs.Of(id)!;
            foreach (float radius in new[] { 4.0f, 4.5f, 5.0f })
            {
                List<Flap> flaps = PairOf((center, rot, half), spec, radius, -FlapStation * radius / HullRadius, 1.0);
                using Built built = Build(flaps, _ => 0.0, radius, SurfaceMeshing.Settings(across));
                (Vector3 c, Quaternion q) = flaps[0].BoxAt(0.0);
                int n = FinPanelSet.Select(built.Mesh.Surface, c, q, flaps[0].Half, built.Mesh.PanelWidth).PanelCount;
                double area = 4.0 * flaps[0].Half.X * flaps[0].Half.Y;
                double kept = n * built.Mesh.PanelWidth * built.Mesh.PanelWidth / area;
                // The pair's authority: both out against both at rest, pitch moment per q about the hull centre, belly first.
                var sets = flaps.Select(f => { (Vector3 fc, Quaternion fq) = f.BoxAt(0.0); return FinPanelSet.Select(built.Mesh.Surface, fc, fq, f.Half, built.Mesh.PanelWidth); }).ToList();
                var fpool = new BufferPool();
                var flow = new AeroSurfaceFlow(built.Mesh.Surface, fpool);
                var law = new LocalInclinationLaw(Mach, Gamma);
                SkinFrictionLaw friction = default;
                float PitchAt(double deg)
                {
                    for (int i = 0; i < flaps.Count; i++)
                        sets[i].Pose(built.Mesh.Surface, flow, flaps[i].Hinge, flaps[i].Spec.VehicleTurn(flaps[i].Part2Vehicle, deg).ToBepuNormalized());
                    flow.Update(Flow);
                    return law.ComputeLoads(flow, in friction, Flow, Vector3.Zero, Vector3.Zero).MomentPerDynamicPressure.X;
                }
                float authority = PitchAt(spec.MaxDeg) - PitchAt(0.0);
                fpool.Clear();
                Console.WriteLine(FormattableString.Invariant($"aero: {id} on a {2 * radius} m hull, {across:F0} across: {n} panels of {built.Mesh.PanelWidth:F2} m, about {100 * kept:F0}% of its {area:F1} m2; the pair out pitches {authority:F1} m3"));
                check(n >= 4 && kept >= 0.3, FormattableString.Invariant($"aero: {id} on a {2 * radius} m hull keeps at least 4 panels and 30% of its area in the mesh"));
            }
        }
    }

    /// <summary>
    /// THE MESH FINER, for vehicles with surfaces (SurfaceMeshing): the 9 m hull with its four flaps meshed
    /// at 8 (stock), 12, 16, 24 and 32 panels across the main section. For each: how much of each flap's area the
    /// mesh keeps, the panels in all, the mesh build, one step's flow and loads, and what the aft flaps
    /// out do to the pitch, the authority the flaps actually have.
    /// </summary>
    internal static void Fineness(XDocument xml, Action<bool, string> check)
    {
        var flaps = new List<Flap>();
        flaps.AddRange(Pair(xml, "7m", HullRadius, FlapStation));
        flaps.AddRange(Pair(xml, "10m", HullRadius, -FlapStation));
        double stockAuthority = double.NaN;
        foreach (float across in new[] { 8f, 12f, 16f, 24f, 32f })
        {
            var settings = SurfaceMeshing.Settings(across);
            var clock = System.Diagnostics.Stopwatch.StartNew();
            double buildMs = double.PositiveInfinity;
            Built? built = null;
            for (int run = 0; run < 3; run++)
            {
                built?.Dispose();
                clock.Restart();
                built = Build(flaps, _ => 0.0, HullRadius, settings);
                buildMs = Math.Min(buildMs, clock.Elapsed.TotalMilliseconds);
            }
            AeroMesh mesh = built!.Mesh;
            var sets = new List<FinPanelSet>();
            var kept = new List<double>();
            foreach (Flap flap in flaps)
            {
                (Vector3 c, Quaternion r) = flap.BoxAt(0.0);
                FinPanelSet set = FinPanelSet.Select(mesh.Surface, c, r, flap.Half, mesh.PanelWidth);
                sets.Add(set);
                kept.Add(set.PanelCount * mesh.PanelWidth * mesh.PanelWidth / (4.0 * flap.Half.X * flap.Half.Y));
            }
            var pool = new BufferPool();
            var flow = new AeroSurfaceFlow(mesh.Surface, pool);
            var law = new LocalInclinationLaw(Mach, Gamma);
            SkinFrictionLaw friction = default;
            Vector3 Pitch(Func<int, double> deg)
            {
                for (int i = 0; i < flaps.Count; i++)
                    sets[i].Pose(mesh.Surface, flow, flaps[i].Hinge, flaps[i].Spec.VehicleTurn(flaps[i].Part2Vehicle, deg(i)).ToBepuNormalized());
                flow.Update(Flow);
                return law.ComputeLoads(flow, in friction, Flow, Vector3.Zero, Vector3.Zero).MomentPerDynamicPressure;
            }
            Vector3 rest = Pitch(_ => 0.0);
            double stepMs = double.PositiveInfinity;
            for (int run = 0; run < 10; run++)
            {
                clock.Restart();
                Pitch(_ => 0.0);
                stepMs = Math.Min(stepMs, clock.Elapsed.TotalMilliseconds);
            }
            double authority = Pitch(i => flaps[i].Name.StartsWith("aft", StringComparison.Ordinal) ? flaps[i].Spec.MaxDeg : 0.0).X - rest.X;
            Pitch(_ => 0.0);
            if (across == 8f)
                stockAuthority = authority;
            Console.WriteLine(FormattableString.Invariant(
                $"aero: {across:F0} across: panels {mesh.PanelWidth:F2} m, {mesh.SolidPanels.Length} solid + {mesh.SheetPanels.Length} sheet; fwd flaps keep {100 * kept[0]:F0}%, aft {100 * kept[2]:F0}%; build {buildMs:F1} ms, flow and loads {stepMs:F2} ms; aft flaps out pitch {authority:F1} m3 ({authority / stockAuthority:F2}x stock)"));
            check(kept[2] >= 0.3 && kept[0] >= 0.3, FormattableString.Invariant($"aero: at {across:F0} across the flaps keep at least 30% of their area"));
            built.Dispose();
            pool.Clear();
        }
    }

    /// <summary>A right and left flap of a size at a station along the hull, seated as the editor would.</summary>
    private static List<Flap> Pair(XDocument xml, string size, float radius, float station, double scale = 1.0)
    {
        return PairOf(RestBox(xml, size), SurfaceSpecs.Of($"KSAero_Subpart_Flap{size}")!, radius, station, scale);
    }

    /// <summary>A right and left flap with a given rest box, at a station along the hull, seated as the editor would.</summary>
    private static List<Flap> PairOf((double3 Center, doubleQuat Rotation, Vector3 Half) rest, SurfaceSpec spec, float radius, float station, double scale)
    {
        (double3 restCenter, doubleQuat restRot, Vector3 half) = rest;
        string end = station > 0 ? "fwd" : "aft";
        return
        [
            // Right side (+X): part -X out along +X, part Z along the hull towards the nose, part Y leeward.
            new Flap($"{end} right", spec, new double3(radius, station, 0), FromAxes(-double3.UnitX, double3.UnitZ, double3.UnitY), restCenter, restRot, half, scale),
            // Left side (-X): turned half a turn about the surface normal, so part Z runs aft and part Y is still leeward.
            new Flap($"{end} left", spec, new double3(-radius, station, 0), FromAxes(double3.UnitX, double3.UnitZ, -double3.UnitY), restCenter, restRot, half, scale),
        ];
    }

    internal static void Run(XDocument xml, Action<bool, string> check)
    {
        Coverage(xml, check);

        var flaps = new List<Flap>();
        flaps.AddRange(Pair(xml, "7m", HullRadius, FlapStation));
        flaps.AddRange(Pair(xml, "10m", HullRadius, -FlapStation));
        foreach (Flap flap in flaps)
        {
            // The seat: hinge on the hull, part -X out of it, part Y towards the leeward side (+Z).
            check(Math.Abs(Len(flap.Hinge) - new Vector2(HullRadius, FlapStation).Length()) < 1e-4, $"aero: {flap.Name} flap hinged on the hull");
            double3 outward = (-double3.UnitX).Transform(flap.Part2Vehicle), lee = double3.UnitY.Transform(flap.Part2Vehicle);
            check(Math.Abs(outward.X * Math.Sign(flap.MountPos.X) - 1) < 1e-6 && Math.Abs(lee.Z - 1) < 1e-6, $"aero: {flap.Name} flap seated out of the hull, folding leeward");
        }

        using var built = Build(flaps, _ => 0.0);
        AeroMesh mesh = built.Mesh;
        Console.WriteLine(FormattableString.Invariant($"aero: 9 m hull with 4 flaps, panel width {mesh.PanelWidth:F2} m, {mesh.SolidPanels.Length} solid + {mesh.SheetPanels.Length} sheet panels"));

        var sets = new List<FinPanelSet>();
        foreach (Flap flap in flaps)
        {
            (Vector3 c, Quaternion r) = flap.BoxAt(0.0);
            FinPanelSet set = FinPanelSet.Select(mesh.Surface, c, r, flap.Half, mesh.PanelWidth);
            sets.Add(set);
            double area = 4.0 * flap.Half.X * flap.Half.Y;
            double kept = set.PanelCount * mesh.PanelWidth * mesh.PanelWidth / area;
            Console.WriteLine(FormattableString.Invariant($"aero: {flap.Name} flap: {set.PanelCount} panels, about {100 * kept:F0}% of its {area:F0} m2"));
            check(set.PanelCount >= 4, $"aero: {flap.Name} flap's panels are found in the mesh ({set.PanelCount})");
        }
        // No panel is claimed twice: the flaps' boxes are far apart.
        var claimed = new HashSet<int>();
        foreach (FinPanelSet set in sets)
            foreach (int p in set.Panels)
                check(claimed.Add(p), $"aero: panel {p} claimed by one flap only");

        var pool = new BufferPool();
        var flow = new AeroSurfaceFlow(mesh.Surface, pool);
        var law = new LocalInclinationLaw(Mach, Gamma);
        SkinFrictionLaw friction = default;

        // Each flap's deflection, posed in the mesh in place; returns force and moment about the origin.
        (Vector3 F, Vector3 M) Loads(Func<int, double> deg)
        {
            for (int i = 0; i < flaps.Count; i++)
                sets[i].Pose(mesh.Surface, flow, flaps[i].Hinge, flaps[i].Spec.VehicleTurn(flaps[i].Part2Vehicle, deg(i)).ToBepuNormalized());
            flow.Update(Flow);
            SurfaceLoads loads = law.ComputeLoads(flow, in friction, Flow, Vector3.Zero, Vector3.Zero);
            return (loads.ForcePerDynamicPressure, loads.MomentPerDynamicPressure);
        }

        string V(Vector3 v) => FormattableString.Invariant($"({v.X,8:F2}, {v.Y,8:F2}, {v.Z,8:F2})");
        bool IsFwd(int i) => flaps[i].Name.StartsWith("fwd", StringComparison.Ordinal);
        bool IsRight(int i) => flaps[i].Name.EndsWith("right", StringComparison.Ordinal);

        var rest = Loads(_ => 0.0);
        var allOut = Loads(i => flaps[i].Spec.MaxDeg);
        var allTucked = Loads(i => flaps[i].Spec.MinDeg);
        var aftOut = Loads(i => IsFwd(i) ? 0.0 : flaps[i].Spec.MaxDeg);
        var fwdOut = Loads(i => IsFwd(i) ? flaps[i].Spec.MaxDeg : 0.0);
        var rightOut = Loads(i => IsRight(i) ? flaps[i].Spec.MaxDeg : 0.0);
        var leftOut = Loads(i => IsRight(i) ? 0.0 : flaps[i].Spec.MaxDeg);
        var back = Loads(_ => 0.0);
        Console.WriteLine($"aero: force/q (m2) and moment/q (m3) about the hull centre, belly first at Mach {Mach}:");
        foreach ((string name, (Vector3 F, Vector3 M) l) in new[] { ("rest", rest), ("all out", allOut), ("all tucked", allTucked), ("aft out", aftOut), ("fwd out", fwdOut), ("right out", rightOut), ("left out", leftOut) })
            Console.WriteLine($"aero:   {name,-11} F {V(l.F)}  M {V(l.M)}");

        check(Vector3.Distance(rest.F, back.F) < 1e-3f && Vector3.Distance(rest.M, back.M) < 1e-2f, "aero: posing back to rest restores the rest loads");
        check(rest.F.Z > 0f, "aero: belly-first drag is along the flow");
        check(allOut.F.Z > rest.F.Z && rest.F.Z > allTucked.F.Z, $"aero: drag rises with fold (tucked {allTucked.F.Z:F1} < rest {rest.F.Z:F1} < out {allOut.F.Z:F1})");
        float aftPitch = aftOut.M.X - rest.M.X, fwdPitch = fwdOut.M.X - rest.M.X;
        check(MathF.Sign(aftPitch) != MathF.Sign(fwdPitch) && MathF.Abs(aftPitch) > 1f && MathF.Abs(fwdPitch) > 1f,
            $"aero: aft and fwd flaps out pitch opposite ways ({aftPitch:F1}, {fwdPitch:F1})");
        float rightRoll = rightOut.M.Y - rest.M.Y, leftRoll = leftOut.M.Y - rest.M.Y;
        check(MathF.Sign(rightRoll) != MathF.Sign(leftRoll) && MathF.Abs(rightRoll) > 1f,
            $"aero: right and left flaps out roll opposite ways ({rightRoll:F1}, {leftRoll:F1})");
        check(MathF.Abs(rest.M.Y) < 0.05f * MathF.Abs(rightRoll) && MathF.Abs(rest.M.Z) < 0.05f * MathF.Abs(rightRoll), "aero: symmetric at rest, no roll or yaw");

        // The turned panels against a full re-mesh at the same fold, one aft flap moved.
        foreach (double deg in new[] { -30.0, 30.0 })
        {
            var posed = Loads(i => i == 3 ? deg : 0.0);
            using var remeshed = Build(flaps, i => i == 3 ? deg : 0.0);
            var remeshFlow = new AeroSurfaceFlow(remeshed.Mesh.Surface, pool);
            remeshFlow.Update(Flow);
            SurfaceLoads full = law.ComputeLoads(remeshFlow, in friction, Flow, Vector3.Zero, Vector3.Zero);
            Vector3 dPosed = posed.F - rest.F;
            Vector3 dFull = full.ForcePerDynamicPressure - rest.F;
            Console.WriteLine($"aero: {flaps[3].Name} at {deg:+0;-0}: force change turned {V(dPosed)}, re-meshed {V(dFull)}");
            check(Vector3.Dot(dPosed, dFull) > 0f, $"aero: {flaps[3].Name} at {deg}: turned panels and a re-mesh agree in direction");
        }
        Loads(_ => 0.0);
    }

    private sealed class Built(AeroMesh mesh, BufferPool pool) : IDisposable
    {
        public readonly AeroMesh Mesh = mesh;

        public void Dispose() => pool.Clear();
    }

    private static Built Build(List<Flap> flaps, Func<int, double> deg, float hullRadius = HullRadius, AeroBodySettings? settings = null)
    {
        var builder = new AeroShapeSetBuilder();
        builder.Add(new AeroShape(AeroShapeKind.Cylinder, Quaternion.Identity, Vector3.Zero, new Vector3(hullRadius, HullHalfLength * hullRadius / HullRadius, 0f)), 0);
        for (int i = 0; i < flaps.Count; i++)
        {
            (Vector3 c, Quaternion r) = flaps[i].BoxAt(deg(i));
            builder.Add(new AeroShape(AeroShapeKind.Box, r, c, flaps[i].Half), i + 1);
        }
        var pool = new BufferPool();
        AeroMesh mesh = AeroAssembly.Build(builder.Build(), settings ?? new AeroBodySettings(), null, pool, out _);
        return new Built(mesh, pool);
    }

    /// <summary>The rest pose of a flap's collider subpart, in the part frame, from the XML.</summary>
    private static (double3 Center, doubleQuat Rotation, Vector3 Half) RestBox(XDocument xml, string size)
    {
        double Attr(XElement? e, string name) => e?.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;
        double3 Vec(XElement? e) => new(Attr(e, "X"), Attr(e, "Y"), Attr(e, "Z"));
        XElement part = xml.Root!.Elements("Part").Single(e => (string)e.Attribute("Id")! == $"KSAero_HingedFlap{size}");
        XElement tf = part.Element("SubParts")!.Elements("SubPart").Single(e => (string)e.Attribute("Key")! == "Flap").Element("Transform")!;
        XElement box = xml.Root.Elements("SubPart").Single(e => (string)e.Attribute("Id")! == $"KSAero_Subpart_Flap{size}").Descendants("Box").Single();
        var half = new Vector3((float)(0.5 * Attr(box.Element("LengthX"), "M")), (float)(0.5 * Attr(box.Element("LengthY"), "M")), (float)(0.5 * Attr(box.Element("LengthZ"), "M")));
        return (Vec(tf.Element("Position")), QuaternionEx.CreateFromXyzRadians(Vec(tf.Element("Rotation"))), half);
    }

    /// <summary>The rotation taking part X, Y, Z to the given vehicle-frame axes.</summary>
    private static doubleQuat FromAxes(double3 x, double3 y, double3 z)
    {
        var m = new Matrix4x4(
            (float)x.X, (float)x.Y, (float)x.Z, 0,
            (float)y.X, (float)y.Y, (float)y.Z, 0,
            (float)z.X, (float)z.Y, (float)z.Z, 0,
            0, 0, 0, 1);
        Quaternion q = Quaternion.CreateFromRotationMatrix(m);
        return new doubleQuat(q.X, q.Y, q.Z, q.W);
    }

    private static float Len(Vector3 v) => v.Length();

    private static Quaternion ToBepuNormalized(this doubleQuat q) => Quaternion.Normalize(q.ToBepu());
}

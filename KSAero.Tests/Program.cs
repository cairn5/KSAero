// Offline checks of KSAero's control surfaces, no game launched: the fin's turn is what it always
// was; each flap in KSAeroParts.xml hangs on its hinge, folds from tucked to straight out across its
// range, and turns the same way in the vehicle frame (the aero panels) as in the part frame (the
// model and collider); and in a stock aero mesh (AeroCheck) the flaps are found and steer.
// Run: dotnet run --project KSAero.Tests
using System.Globalization;
using System.Xml.Linq;
using Brutal.Numerics;
using KSA;
using KSAero;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

int failures = 0, checks = 0;
void Check(bool ok, string what)
{
    checks++;
    if (!ok)
    {
        failures++;
        Console.WriteLine($"FAIL  {what}");
    }
}

double Len(double3 v) => Math.Sqrt(v.X * v.X + v.Y * v.Y + v.Z * v.Z);
bool Near(double3 a, double3 b, double tol = 1e-4) => Len(a - b) < tol;
string S(double3 v) => $"({v.X:F4}, {v.Y:F4}, {v.Z:F4})";
const double Deg = Math.PI / 180.0;

// ---- The surface catalogue: the file format ----

{
    XDocument Doc(string body) => XDocument.Parse($"<KSAeroSurfaces>{body}</KSAeroSurfaces>", LoadOptions.SetLineInfo);
    var table = new Dictionary<string, SurfaceSpec>(StringComparer.Ordinal);
    var by = new Dictionary<string, string>(StringComparer.Ordinal);
    var problems = new List<string>();
    int added = SurfaceCatalog.Read(Doc("""
        <Fin MaxDeg="20" RateDegS="10"><Subpart Id="A" /><Subpart Id="B" /></Fin>
        <Flap><Subpart Id="C" /></Flap>
        <Flap FoldRangeDeg="100" RestFoldDeg="40" RateDegS="15"><Axis X="0" Y="0" Z="-1" /><Pivot X="0.5" /><Subpart Id="D" /></Flap>
        """), "one", table, by, problems);
    Check(added == 4 && problems.Count == 0, $"catalogue: a good file adds its 4 subparts with no problems ({added}, {string.Join("; ", problems)})");
    Check(ReferenceEquals(table["A"], table["B"]), "catalogue: an entry's subparts share one spec");
    Check(table["A"].Kind == SurfaceKind.Fin && table["A"].MinDeg == -20 && table["A"].MaxDeg == 20 && table["A"].RateDegS == 10 && Near(table["A"].AxisPart, double3.UnitX, 1e-15),
        "catalogue: a fin takes its settings, MinDeg defaulting to -MaxDeg, hinged on part X");
    SurfaceSpec c = table["C"];
    Check(c.Kind == SurfaceKind.Flap && c.MinDeg == -SurfaceSpecs.FlapRestFoldDeg && c.MaxDeg == SurfaceSpecs.FlapFoldRangeDeg - SurfaceSpecs.FlapRestFoldDeg
        && c.RateDegS == SurfaceSpecs.FlapRateDegS && Near(c.AxisPart, double3.UnitZ, 1e-15) && Near(c.PivotPart, double3.Zero, 1e-15), "catalogue: a bare flap takes the defaults");
    SurfaceSpec d = table["D"];
    Check(d.MinDeg == -40 && d.MaxDeg == 60 && d.RestFoldDeg == 40 && d.RateDegS == 15 && Near(d.AxisPart, -double3.UnitZ, 1e-15) && Near(d.PivotPart, new double3(0.5, 0, 0), 1e-15),
        "catalogue: a flap takes its fold, rate, axis and pivot");

    problems.Clear();
    added = SurfaceCatalog.Read(Doc("""
        <Flap><Subpart Id="A" /><Subpart Id="E" /></Flap>
        <Wing><Subpart Id="F" /></Wing>
        <Fin MaxDeg="lots"><Subpart Id="G" /></Fin>
        <Fin MinDeg="5" MaxDeg="30"><Subpart Id="H" /></Fin>
        <Flap />
        """), "two", table, by, problems);
    Check(added == 1 && table.ContainsKey("E") && !table.ContainsKey("F") && !table.ContainsKey("G") && !table.ContainsKey("H"), "catalogue: only the good subpart of a bad file is added");
    Check(table["A"].Kind == SurfaceKind.Fin && problems.Any(p => p.Contains("A is already declared by one")), "catalogue: a subpart declared twice keeps its first declaration, and says so");
    Check(problems.Any(p => p.Contains("<Wing>")) && problems.Any(p => p.Contains("\"lots\"")) && problems.Any(p => p.Contains("rest pose")) && problems.Any(p => p.Contains("lists no")),
        $"catalogue: unknown kinds, bad numbers, rest outside the range and empty entries are reported ({problems.Count})");
    Check(problems.All(p => p.Contains(" at line ")), "catalogue: problems give the line");

    const double SeaLevel = 1.2, TailFirst = 180.0;
    // The park: a fin at ParkDeg, a flap at ParkFoldDeg (from tucked); none without ParkBelowKPa; outside the range refused.
    problems.Clear();
    added = SurfaceCatalog.Read(Doc("""
        <Fin ParkBelowKPa="2"><Subpart Id="P1" /></Fin>
        <Flap FoldRangeDeg="60.5" RestFoldDeg="60" ParkBelowKPa="1.5" ParkFoldDeg="0"><Subpart Id="P2" /></Flap>
        <Fin ParkBelowKPa="2" ParkDeg="60"><Subpart Id="P3" /></Fin>
        <Fin ParkBelowKPa="-1"><Subpart Id="P4" /></Fin>
        <Fin ParkBelowKPa="1" ParkOnlyLit="true"><Subpart Id="P5" /></Fin>
        <Fin ParkBelowKPa="1" ParkMinDensity="0.01"><Subpart Id="P6" /></Fin>
        <Fin ParkBelowKPa="1" ParkMinDensity="-1"><Subpart Id="P7" /></Fin>
        <Fin ParkBelowKPa="1" ParkMinAoADeg="0"><Subpart Id="P8" /></Fin>
        <Fin ParkBelowKPa="1" ParkMinAoADeg="200"><Subpart Id="P9" /></Fin>
        """), "park", table, by, problems);
    SurfaceSpec p1 = table["P1"], p2 = table["P2"];
    SurfaceSpec p5 = table["P5"];
    Check(p5.ParkOnlyLit && !p1.ParkOnlyLit && !p5.ParkedAt(false, 500.0, SeaLevel, TailFirst, lit: false) && p5.ParkedAt(false, 500.0, SeaLevel, TailFirst, lit: true) && p5.ParkedAt(true, 500.0, SeaLevel, TailFirst, lit: false)
        && !p5.ParkedAt(true, 1300.0, SeaLevel, TailFirst, lit: false) && p1.ParkedAt(false, 500.0, SeaLevel, TailFirst, lit: false),
        "park: ParkOnlyLit enters only with an engine lit and holds on the pressure alone once in");
    Check(added == 5 && p1.Parks && p1.ParkBelowPa == 2000.0 && p1.ParkDeg == 0.0 && p2.Parks && p2.ParkBelowPa == 1500.0 && p2.ParkDeg == -60.0
        && !table.ContainsKey("P3") && !table.ContainsKey("P4") && !table.ContainsKey("P7") && !table.ContainsKey("P9") && problems.Count(p => p.Contains("the park")) == 4 && !table["E"].Parks,
        $"catalogue: a fin parks at ParkDeg, a flap at its fold from tucked, a bad park is refused, none by default ({added}, {string.Join("; ", problems)})");
    Check(p1.ParkedAt(false, 1999.0, SeaLevel, TailFirst) && !p1.ParkedAt(false, 2001.0, SeaLevel, TailFirst) && p1.ParkedAt(true, 2400.0, SeaLevel, TailFirst) && !p1.ParkedAt(true, 2600.0, SeaLevel, TailFirst)
        && p1.ParkedAt(true, double.NaN, SeaLevel, TailFirst) && !p1.ParkedAt(false, double.NaN, SeaLevel, TailFirst) && !table["E"].ParkedAt(true, 0.0, SeaLevel, TailFirst),
        "park: in under the pressure, out only over 1.25 of it, as it was when the pressure is unknown");
    Check(p1.ParkedAt(true, 500.0, double.NaN, TailFirst) && !p1.ParkedAt(false, 500.0, double.NaN, TailFirst) && p1.ParkMinDensity == SurfaceSpec.DefaultParkMinDensity
        && !p1.ParkedAt(false, 500.0, 0.29, TailFirst) && p1.ParkedAt(false, 500.0, 0.31, TailFirst) && p1.ParkedAt(true, 500.0, 0.25, TailFirst) && !p1.ParkedAt(true, 500.0, 0.23, TailFirst)
        && table["P6"].ParkedAt(false, 500.0, 0.02, TailFirst) && !table["P6"].ParkedAt(false, 500.0, 0.005, TailFirst),
        "park: only in air of ParkMinDensity or more, out under 0.8 of it, as it was when the density is unknown");

    Check(!p1.ParkedAt(false, 500.0, SeaLevel, 0.0) && !p1.ParkedAt(false, 500.0, SeaLevel, 89.0) && p1.ParkedAt(false, 500.0, SeaLevel, 91.0)
        && p1.ParkedAt(true, 500.0, SeaLevel, 81.0) && !p1.ParkedAt(true, 500.0, SeaLevel, 79.0) && p1.ParkedAt(true, 500.0, SeaLevel, double.NaN)
        && !p1.ParkedAt(false, 500.0, SeaLevel, double.NaN) && table["P8"].ParkedAt(false, 500.0, SeaLevel, 5.0),
        "park: only tail first (ParkMinAoADeg), out 10 deg under it, as it was when the angle is unknown");
    Check(Math.Abs(SurfaceSpec.AoADeg(new double3(50, 0, 0))) < 1e-6 && Math.Abs(SurfaceSpec.AoADeg(new double3(-50, 0, 0)) - 180.0) < 1e-6
        && Math.Abs(SurfaceSpec.AoADeg(new double3(0, 0, -50)) - 90.0) < 1e-6 && double.IsNaN(SurfaceSpec.AoADeg(new double3(9, 0, 0))) && double.IsNaN(SurfaceSpec.AoADeg(double3.Zero)),
        "park: the angle of attack is 0 nose first, 180 tail first, unknown under 10 m/s");

    // A flight to orbit and back, on Starship's flap (0.8 kPa, only lit): (q Pa, density kg/m^3, deg from nose first, lit, parked). Parked in thin air it stayed folded up to
    // 1 kPa of the entry (2026-12-13 to 12-15).
    var flap = new SurfaceSpec(SurfaceKind.Flap, double3.UnitZ, double3.Zero, -60.0, 0.5, 30.0, 60.0) { ParkBelowPa = 800.0, ParkDeg = -60.0, ParkOnlyLit = true };
    bool parked = false;
    foreach ((string leg, double q, double density, double aoa, bool lit, bool want) in new[]
    {
        ("ignition on the pad", 0.0, 1.2, double.NaN, true, false),
        ("liftoff", 100.0, 1.2, 2.0, true, false),
        ("ascent, max q", 30000.0, 0.4, 2.0, true, false),
        ("ascent, leaving the air", 500.0, 2e-4, 2.0, true, false),
        ("coast in orbit", 0.0, 0.0, 90.0, false, false),
        ("deorbit burn", 0.0, 0.0, 180.0, true, false),
        ("top of the entry", 80.0, 3e-6, 55.0, false, false),
        ("entry", 700.0, 3e-5, 55.0, false, false),
        ("entry, peak", 4000.0, 1e-3, 55.0, false, false),
        ("belly flop", 1400.0, 1.0, 90.0, false, false),
        ("flip", 1200.0, 1.2, 130.0, true, false),
        ("landing burn", 700.0, 1.2, 178.0, true, true),
        ("caught, engine out", 0.0, 1.2, double.NaN, false, true),
        ("lifting off again", 300.0, 1.2, 2.0, true, false),
    })
    {
        parked = flap.ParkedAt(parked, q, density, aoa, lit);
        Check(parked == want, $"park over a flight, {leg}: {(want ? "parked" : "free")}");
    }
    // Parked in thin air by anything before, it comes out at once.
    Check(!flap.ParkedAt(true, 0.0, 0.0, 180.0, lit: true), "park: a parked surface leaves it in thin air, engine lit or not");
}

// ---- The surface catalogue: KSAero's own file, and KSAStarship's when it is checked out beside this repo ----

var surfaceFiles = new List<(string, string)> { ("KSAero", Path.Combine(AppContext.BaseDirectory, SurfaceCatalog.FileName)) };
string starshipSurfaces = Environment.GetEnvironmentVariable("KSASTARSHIP_SURFACES")
    ?? Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "..", "KSAStarship", "mod", SurfaceCatalog.FileName));
if (File.Exists(starshipSurfaces))
    surfaceFiles.Add(("KSAStarship", starshipSurfaces));
else
    Console.WriteLine($"catalogue: KSAStarship's {SurfaceCatalog.FileName} not found at {starshipSurfaces} (set KSASTARSHIP_SURFACES); its surfaces not checked");
{
    var problems = new List<string>();
    var counts = new Dictionary<string, int>();
    SurfaceSpecs.Install(SurfaceCatalog.ReadAll(surfaceFiles, problems, counts));
    foreach (string p in problems)
        Console.WriteLine($"catalogue: {p}");
    Check(problems.Count == 0, "catalogue: the mods' files read with no problems");
    Check(counts.GetValueOrDefault("KSAero") == 8, $"catalogue: KSAero declares its 8 surface subparts ({counts.GetValueOrDefault("KSAero")})");
    Console.WriteLine("catalogue: " + string.Join(", ", counts.Select(kv => $"{kv.Key} {kv.Value}")));
}

// ---- The fin: unchanged ----

SurfaceSpec fin = SurfaceSpecs.Of("KSAero_Subpart_FinBlade1m")!;
foreach (string id in new[] { "KSAero_Subpart_FinBlade2m", "KSAero_Subpart_FinBlade3m", "KSAero_Subpart_FinBladeLook3m" })
    Check(ReferenceEquals(SurfaceSpecs.Of(id), fin), $"fin {id} shares the fins' spec");
Check(fin.Kind == SurfaceKind.Fin && fin.MinDeg == -45.0 && fin.MaxDeg == 45.0 && fin.RateDegS == 30.0, "fin range and rate are +/-45 deg at 30 deg/s");
var points = new[] { new double3(-0.5, 0, 0), new double3(-1.5, 0.01, 0.7), new double3(0.3, -2, 1.1) };
foreach (double deg in new[] { -45.0, -12.3, 0.0, 0.1, 30.0, 45.0 })
{
    // As FinActuators posed a blade before flaps: about part X through the part origin.
    doubleQuat old = doubleQuat.CreateFromAxisAngle(double3.UnitX, deg * Math.PI / 180.0);
    doubleQuat now = fin.Turn(deg);
    Check(now.X == old.X && now.Y == old.Y && now.Z == old.Z && now.W == old.W, $"fin turn at {deg} deg is bit-identical");
    foreach (double3 p in points)
    {
        double3 was = p.Transform(old), turned = fin.TurnPoint(p, now);
        Check(was.X == turned.X && was.Y == turned.Y && was.Z == turned.Z, $"fin blade position at {deg} deg is bit-identical");
    }
}
double3 finHinge = fin.PivotInVehicle(new double3(1.25, -3.5, 7.0), doubleQuat.CreateFromAxisAngle(double3.Normalize(new double3(1, 2, 3)), 0.7), new double3(1.5, 1.5, 1.5));
Check(finHinge.X == 1.25 && finHinge.Y == -3.5 && finHinge.Z == 7.0, "fin hinge is the part origin");

// ---- Actuator steps, for both kinds ----

foreach (SurfaceSpec spec in new[] { fin, SurfaceSpecs.Of("KSAero_Subpart_Flap10m")! })
{
    double at = 0.0;
    at = spec.Step(at, 1000.0, 0.5);
    Check(Math.Abs(at - spec.RateDegS * 0.5) < 1e-12, $"{spec.Kind} slews at its rate");
    for (int i = 0; i < 100; i++)
        at = spec.Step(at, 1000.0, 0.5);
    Check(at == spec.MaxDeg, $"{spec.Kind} stops at its max");
    for (int i = 0; i < 100; i++)
        at = spec.Step(at, -1000.0, 0.5);
    Check(at == spec.MinDeg, $"{spec.Kind} stops at its min");
    Check(spec.Step(at, spec.MinDeg + 0.05, 1.0) == spec.MinDeg + 0.05, $"{spec.Kind} reaches a near command");
}

// ---- The flaps: spec ----

foreach ((string name, SurfaceSpec spec) in new[] { ("10m", SurfaceSpecs.Of("KSAero_Subpart_Flap10m")!), ("7m", SurfaceSpecs.Of("KSAero_Subpart_Flap7m")!) })
{
    Check(spec.Kind == SurfaceKind.Flap, $"flap {name} is a flap");
    Check(spec.FoldDeg(spec.MinDeg) == 0.0 && spec.FoldDeg(0.0) == SurfaceSpecs.FlapRestFoldDeg && spec.FoldDeg(spec.MaxDeg) == SurfaceSpecs.FlapFoldRangeDeg,
        $"flap {name} folds 0 (tucked) at min, rest at 0, full range at max");
    Check(spec.MinDeg < 0.0 && spec.MaxDeg > 0.0, $"flap {name} rest is inside its range, as AFC's sweep needs");
    Check(Near(spec.AxisPart, double3.UnitZ, 1e-15) && Near(spec.PivotPart, double3.Zero, 1e-15), $"flap {name} hinges on part Z through the origin");
}

// ---- The flaps: parts ----

XDocument xml = XDocument.Load(Path.Combine(AppContext.BaseDirectory, "KSAeroParts.xml"));
double Attr(XElement? e, string name) => e?.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;
double3 Vec(XElement? e) => new(Attr(e, "X"), Attr(e, "Y"), Attr(e, "Z"));

var subpartIds = xml.Root!.Elements("SubPart").Select(e => (string)e.Attribute("Id")!).ToHashSet();
// KSAStarship's surfaces are defined in that mod; AeroCheck meshes them from its XML when it is there.
foreach (string id in SurfaceSpecs.ByMovingSubpart.Keys.Where(id => id.StartsWith("KSAero_", StringComparison.Ordinal)))
    Check(subpartIds.Contains(id), $"surface subpart {id} is defined in the XML");

foreach ((string name, double chord, double span) in new[] { ("10m", 10.0, 5.0), ("7m", 7.0, 4.0) })
{
    XElement part = xml.Root.Elements("Part").Single(e => (string)e.Attribute("Id")! == $"KSAero_HingedFlap{name}");
    SurfaceSpec spec = SurfaceSpecs.Of($"KSAero_Subpart_Flap{name}")!;
    Check(ReferenceEquals(spec, SurfaceSpecs.Of($"KSAero_Subpart_FlapLook{name}")), $"flap {name}: look and collider share a spec");

    // The collider: span along its local X, chord along local Y, 10 mm thin in Z.
    XElement box = xml.Root.Elements("SubPart").Single(e => (string)e.Attribute("Id")! == $"KSAero_Subpart_Flap{name}").Descendants("Box").Single();
    Check(Attr(box.Element("LengthX"), "M") == span && Attr(box.Element("LengthY"), "M") == chord && Attr(box.Element("LengthZ"), "M") == 0.01,
        $"flap {name}: collider {span} x {chord} x 0.01 m");

    var poses = part.Element("SubParts")!.Elements("SubPart").Select(s => s.Element("Transform")!).ToList();
    Check(poses.Count == 2, $"flap {name}: a look and a collider subpart");
    foreach (XElement tf in poses)
    {
        double3 center = Vec(tf.Element("Position"));
        doubleQuat rest = QuaternionEx.CreateFromXyzRadians(Vec(tf.Element("Rotation")));
        double3 spanDir = double3.UnitX.Transform(rest), chordDir = double3.UnitY.Transform(rest);
        Check(Near(chordDir, double3.UnitZ) || Near(chordDir, -double3.UnitZ), $"flap {name}: chord runs along the hinge (part Z), is {S(chordDir)}");

        // The root edge is the end of the span nearer the hinge line.
        double3 endA = center + spanDir * (0.5 * span), endB = center - spanDir * (0.5 * span);
        double3 root = Len(new double3(endA.X, endA.Y, 0)) < Len(new double3(endB.X, endB.Y, 0)) ? endA : endB;
        double3 tip = root == endA ? endB : endA;
        Check(Near(root, double3.Zero), $"flap {name}: root edge on the hinge, at {S(root)}");

        // Built half out: 45 deg from straight out (-X) towards the leeward side (+Y).
        double r = SurfaceSpecs.FlapRestFoldDeg * Deg;
        Check(Near((tip - root) / span, new double3(-Math.Sin(r), Math.Cos(r), 0)), $"flap {name}: built at {SurfaceSpecs.FlapRestFoldDeg} deg fold, tip at {S(tip)}");

        foreach (double deg in new[] { spec.MinDeg, -10.0, 0.0, 17.0, spec.MaxDeg })
        {
            doubleQuat turn = spec.Turn(deg);
            double3 rootAt = spec.TurnPoint(root, turn), tipAt = spec.TurnPoint(tip, turn);
            Check(Near(rootAt, root), $"flap {name} at {deg} deg: root edge stays on the hinge");
            double fold = spec.FoldDeg(deg) * Deg;
            Check(Near((tipAt - rootAt) / span, new double3(-Math.Sin(fold), Math.Cos(fold), 0)), $"flap {name} at {deg} deg: folded {spec.FoldDeg(deg)} deg, tip at {S(tipAt)}");
        }
        Check(Near(spec.TurnPoint(tip, spec.Turn(spec.MaxDeg)), new double3(-span, 0, tip.Z)), $"flap {name}: straight out along -X at max");
        Check(Near(spec.TurnPoint(tip, spec.Turn(spec.MinDeg)), new double3(0, span, tip.Z)), $"flap {name}: tucked towards +Y at min");

        // The aero panels turn in the vehicle frame about the hinge; the model and collider in the part
        // frame. For a flap mounted at any pose on a hull, both must land the tip in the same place.
        var mounts = new[]
        {
            (Pos: new double3(4.5, 0, 12), Rot: doubleQuat.CreateFromAxisAngle(double3.UnitY, 0.4)),
            (Pos: new double3(-4.5, 0.2, -6), Rot: doubleQuat.Concatenate(doubleQuat.CreateFromAxisAngle(double3.UnitX, Math.PI), doubleQuat.CreateFromAxisAngle(double3.UnitZ, 2.1))),
            (Pos: new double3(1, -3, 2), Rot: doubleQuat.CreateFromAxisAngle(double3.Normalize(new double3(-1, 2, 0.5)), -1.3)),
        };
        foreach ((double3 pos, doubleQuat p2v) in mounts)
        {
            double3 hinge = spec.PivotInVehicle(pos, p2v, double3.One);
            foreach (double deg in new[] { spec.MinDeg, 0.0, spec.MaxDeg, 23.4 })
            {
                double3 viaPart = pos + spec.TurnPoint(tip, spec.Turn(deg)).Transform(p2v);
                double3 tipVehicle = pos + tip.Transform(p2v);
                double3 viaVehicle = hinge + (tipVehicle - hinge).Transform(spec.VehicleTurn(p2v, deg));
                Check(Near(viaPart, viaVehicle, 1e-9), $"flap {name} at {deg} deg: aero panels and model agree, {S(viaPart)} vs {S(viaVehicle)}");
            }
        }
    }

    // The mass sits at the flap's centre at rest.
    XElement mass = part.Descendants("SolidCuboidMass").Single();
    double3 massAt = Vec(mass.Element("LocationAsmb"));
    Check(Near(massAt, Vec(poses[1].Element("Position"))), $"flap {name}: mass at the flap centre {S(massAt)}");
}

// ---- Offline aero: the flaps on a 9 m hull in stock's own mesh ----

AeroCheck.Run(xml, Check);
AeroCheck.StarshipCoverage(Check);
AeroCheck.StarshipCoverage(Check, SurfaceMeshing.PanelsAcross);
AeroCheck.Fineness(xml, Check);

Console.WriteLine(failures == 0 ? $"All {checks} checks passed." : $"{failures} of {checks} checks failed.");
return failures == 0 ? 0 : 1;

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

// ---- The fin: unchanged ----

SurfaceSpec fin = SurfaceSpecs.Fin;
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

foreach (SurfaceSpec spec in new[] { fin, SurfaceSpecs.Flap10m })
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

foreach ((string name, SurfaceSpec spec) in new[] { ("10m", SurfaceSpecs.Flap10m), ("7m", SurfaceSpecs.Flap7m) })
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
foreach (string id in SurfaceSpecs.ByMovingSubpart.Keys)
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

Console.WriteLine(failures == 0 ? $"All {checks} checks passed." : $"{failures} of {checks} checks failed.");
return failures == 0 ? 0 : 1;

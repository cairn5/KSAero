using System.Globalization;
using System.Xml.Linq;
using Brutal.Logging;
using Brutal.Numerics;
using KSA;

namespace KSAero;

/// <summary>
/// Reads the control surfaces every mod declares in a KSAeroSurfaces.xml in its folder, KSAero's
/// own included, and installs them in <see cref="SurfaceSpecs"/>. A parts mod gets its surfaces
/// moved by KSAero, and flown by AFC through KSAero, by shipping this file beside its parts: no
/// code, and no change to KSAero.
///
/// The file:
/// <code>
/// &lt;KSAeroSurfaces&gt;
///   &lt;!-- An all-moving fin: turns about part X through the part origin. --&gt;
///   &lt;Fin MaxDeg="45" RateDegS="30"&gt;
///     &lt;Subpart Id="MyMod_Subpart_FinBlade" /&gt;
///   &lt;/Fin&gt;
///   &lt;!-- A hinged flap: folds about part Z through the part origin, from tucked against the hull
///        (towards part +Y) to straight out (part -X), built RestFoldDeg out from tucked. --&gt;
///   &lt;Flap FoldRangeDeg="90" RestFoldDeg="60" RateDegS="30"&gt;
///     &lt;Subpart Id="MyMod_Subpart_FlapLeft" /&gt;
///     &lt;Subpart Id="MyMod_Subpart_FlapRight" /&gt;
///   &lt;/Flap&gt;
/// &lt;/KSAeroSurfaces&gt;
/// </code>
/// THE PARK, optional on either kind: ParkBelowKPa="2" holds the surface at a set deflection whenever the
/// dynamic pressure is under 2 kPa, whatever commands it (AFC's plan, the debug window), and tells AFC it
/// is held (AfcSurfaces). A fin parks at ParkDeg (default 0, its rest); a flap at ParkFoldDeg, its fold
/// out from tucked (0: folded flat against the hull; default its rest fold). The park must lie inside
/// the range. ParkOnlyLit="true" enters the park only with an engine lit (a landing burn, not a glide or
/// a belly flop, which can fall slower than the park's pressure); the engine going out does not end it.
/// ParkMinDensity (kg/m^3, default 0.3, Earth's air at about 12 km) is the thinnest air it parks in: an
/// ascent, a deorbit burn or the top of an entry is under the pressure too, and needs its surfaces.
/// ParkMinAoADeg (degrees from nose first, 0, to tail first, 180; default 90) is the least angle of
/// attack it parks at: a tail-first landing, not a nose-first liftoff. Under 10 m/s there is no angle
/// to read: a parked surface stays parked and a free one free.
///
/// Every setting is optional and defaults to <see cref="SurfaceSpecs"/>' (a fin's MinDeg defaults
/// to -MaxDeg). A surface may give its own hinge in part coordinates with &lt;Axis X Y Z/&gt; and
/// &lt;Pivot X Y Z/&gt; children. The subparts an entry lists share one spec: list a surface's look
/// subpart beside its collider subpart where they are separate. Each moving subpart carries the box
/// collider stock aero meshes, as KSAero's own surfaces do; the rest pose (0 deflection) must lie
/// inside the range, since that is the pose every aero mesh is gathered at.
///
/// A subpart declared twice keeps its first declaration (KSAero's own file is read first, then the
/// other mods in load order) and the later one is reported.
/// </summary>
public static class SurfaceCatalog
{
    public const string FileName = "KSAeroSurfaces.xml";

    /// <summary>Reads the files in order into one table, reporting each problem; returns the subparts declared per source.</summary>
    public static Dictionary<string, SurfaceSpec> ReadAll(IEnumerable<(string Source, string Path)> files, List<string> problems, Dictionary<string, int>? countBySource = null)
    {
        var table = new Dictionary<string, SurfaceSpec>(StringComparer.Ordinal);
        var declaredBy = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach ((string source, string path) in files)
        {
            XDocument doc;
            try
            {
                doc = XDocument.Load(path, LoadOptions.SetLineInfo);
            }
            catch (Exception e)
            {
                problems.Add($"{source}: {FileName} could not be read: {e.Message}");
                continue;
            }
            int added = Read(doc, source, table, declaredBy, problems);
            if (countBySource != null)
                countBySource[source] = added;
        }
        return table;
    }

    /// <summary>Adds one file's surfaces to the table; returns how many subparts it added.</summary>
    public static int Read(XDocument doc, string source, Dictionary<string, SurfaceSpec> table, Dictionary<string, string> declaredBy, List<string> problems)
    {
        XElement? root = doc.Root;
        if (root == null || root.Name.LocalName != "KSAeroSurfaces")
        {
            problems.Add($"{source}: {FileName} has no <KSAeroSurfaces> root");
            return 0;
        }
        int added = 0;
        foreach (XElement e in root.Elements())
        {
            string where = $"{source}: <{e.Name.LocalName}> at line {((System.Xml.IXmlLineInfo)e).LineNumber}";
            SurfaceSpec? spec;
            try
            {
                spec = e.Name.LocalName switch
                {
                    "Fin" => FinOf(e),
                    "Flap" => FlapOf(e),
                    _ => null,
                };
            }
            catch (FormatException ex)
            {
                problems.Add($"{where}: {ex.Message}");
                continue;
            }
            if (spec == null)
            {
                problems.Add($"{where}: not a surface kind KSAero knows (Fin, Flap)");
                continue;
            }
            if (!(spec.MinDeg < 0.0 && spec.MaxDeg > 0.0) || !(spec.RateDegS > 0.0))
            {
                problems.Add($"{where}: the rest pose (0) must lie inside the range ({spec.MinDeg}..{spec.MaxDeg} deg) and the rate ({spec.RateDegS} deg/s) be positive");
                continue;
            }
            if (e.Attribute("ParkBelowKPa") != null && (!spec.Parks || spec.ParkDeg < spec.MinDeg || spec.ParkDeg > spec.MaxDeg))
            {
                problems.Add($"{where}: the park ({spec.ParkDeg} deg below {spec.ParkBelowPa / 1000.0} kPa) must be a positive pressure and lie inside the range ({spec.MinDeg}..{spec.MaxDeg} deg)");
                continue;
            }
            if (e.Attribute("ParkMinDensity") != null && !(spec.ParkMinDensity >= 0.0))
            {
                problems.Add($"{where}: the park's least air density ({spec.ParkMinDensity} kg/m^3) must not be negative");
                continue;
            }
            if (e.Attribute("ParkMinAoADeg") != null && !(spec.ParkMinAoADeg >= 0.0 && spec.ParkMinAoADeg <= 180.0))
            {
                problems.Add($"{where}: the park's least angle of attack ({spec.ParkMinAoADeg} deg) must lie in 0..180");
                continue;
            }
            var ids = e.Elements("Subpart").Select(s => (string?)s.Attribute("Id")).ToList();
            if (ids.Count == 0)
                problems.Add($"{where}: lists no <Subpart Id=\"...\"/>");
            foreach (string? id in ids)
            {
                if (string.IsNullOrWhiteSpace(id))
                {
                    problems.Add($"{where}: a <Subpart> has no Id");
                    continue;
                }
                if (declaredBy.TryGetValue(id, out string? first))
                {
                    problems.Add($"{where}: {id} is already declared by {first}; that declaration stands");
                    continue;
                }
                table[id] = spec;
                declaredBy[id] = source;
                added++;
            }
        }
        return added;
    }

    private static SurfaceSpec FinOf(XElement e)
    {
        double max = Num(e, "MaxDeg", SurfaceSpecs.FinMaxDeg);
        return new SurfaceSpec(SurfaceKind.Fin, Vec(e, "Axis", double3.UnitX), Vec(e, "Pivot", double3.Zero),
            Num(e, "MinDeg", -max), max, Num(e, "RateDegS", SurfaceSpecs.FinRateDegS))
        {
            ParkBelowPa = Num(e, "ParkBelowKPa", double.NaN) * 1000.0,
            ParkDeg = Num(e, "ParkDeg", 0.0),
            ParkOnlyLit = Bool(e, "ParkOnlyLit"),
            ParkMinDensity = Num(e, "ParkMinDensity", SurfaceSpec.DefaultParkMinDensity),
            ParkMinAoADeg = Num(e, "ParkMinAoADeg", SurfaceSpec.DefaultParkMinAoADeg),
        };
    }

    private static SurfaceSpec FlapOf(XElement e)
    {
        double range = Num(e, "FoldRangeDeg", SurfaceSpecs.FlapFoldRangeDeg);
        double rest = Num(e, "RestFoldDeg", SurfaceSpecs.FlapRestFoldDeg);
        return new SurfaceSpec(SurfaceKind.Flap, Vec(e, "Axis", double3.UnitZ), Vec(e, "Pivot", double3.Zero),
            -rest, range - rest, Num(e, "RateDegS", SurfaceSpecs.FlapRateDegS), rest)
        {
            ParkBelowPa = Num(e, "ParkBelowKPa", double.NaN) * 1000.0,
            ParkDeg = Num(e, "ParkFoldDeg", rest) - rest,
            ParkOnlyLit = Bool(e, "ParkOnlyLit"),
            ParkMinDensity = Num(e, "ParkMinDensity", SurfaceSpec.DefaultParkMinDensity),
            ParkMinAoADeg = Num(e, "ParkMinAoADeg", SurfaceSpec.DefaultParkMinAoADeg),
        };
    }

    private static double Num(XElement e, string name, double fallback)
    {
        if (e.Attribute(name) is not { } a)
            return fallback;
        if (!double.TryParse(a.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) || !double.IsFinite(v))
            throw new FormatException($"{name}=\"{a.Value}\" is not a number");
        return v;
    }

    private static bool Bool(XElement e, string name)
    {
        if (e.Attribute(name) is not { } a)
            return false;
        return a.Value.Trim().ToLowerInvariant() switch
        {
            "true" or "1" => true,
            "false" or "0" => false,
            _ => throw new FormatException($"{name}=\"{a.Value}\" is not true or false"),
        };
    }

    private static double3 Vec(XElement e, string child, double3 fallback)
    {
        if (e.Element(child) is not { } c)
            return fallback;
        var v = new double3(Num(c, "X", 0.0), Num(c, "Y", 0.0), Num(c, "Z", 0.0));
        if (v.X == 0.0 && v.Y == 0.0 && v.Z == 0.0 && child == "Axis")
            throw new FormatException("<Axis> is zero");
        return v;
    }

    /// <summary>
    /// In the game, once every mod has loaded: reads the file from every enabled mod's folder,
    /// KSAero's first, installs the surfaces and logs what came from where.
    /// </summary>
    internal static void LoadFromMods()
    {
        var files = new List<(string Source, string Path)>();
        foreach (ModEntry entry in ModLibrary.Manifest.Mods.Where(m => m.Enabled).OrderBy(m => m.Id == "KSAero" ? 0 : 1))
        {
            string? dir = ModLibrary.Find(entry.Id)?.DirectoryPath;
            if (string.IsNullOrEmpty(dir))
                continue;
            string path = Path.Combine(dir, FileName);
            if (File.Exists(path))
                files.Add((entry.Id, path));
        }
        var problems = new List<string>();
        var counts = new Dictionary<string, int>();
        Dictionary<string, SurfaceSpec> table = ReadAll(files, problems, counts);
        SurfaceSpecs.Install(table);
        foreach (string problem in problems)
            DefaultCategory.Log.Warning($"[KSAero] {problem}");
        string from = counts.Count == 0 ? "none" : string.Join(", ", counts.Select(kv => $"{kv.Key} {kv.Value}"));
        DefaultCategory.Log.Info($"[KSAero] {table.Count} surface subparts declared ({from}).");
    }
}

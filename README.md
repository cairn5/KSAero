# KSAero

Control surfaces for Kitten Space Agency, to stand in until the game has its own. KSA 5901's stock
aerodynamics builds the vehicle's aero mesh from part colliders and flies it with a supersonic
panel method, so a part that moves its collider is flown where it is. KSAero adds parts that do.

Written against the [StarMap](https://github.com/StarMapLoader/StarMap) loader and tested against
KSA `v2026.11.16.5901`. Earlier versions replaced stock's drag with a body-of-revolution model;
stock aero is better than that now, so it is gone.

## Parts

All are in the **Aero** category of the part picker and attach to a hull like a landing leg.

| Part | Blade (span x chord) | Mass |
|---|---|---|
| All-Moving Fin 1 m | 1 m x 1 m, 35 mm | 40 kg |
| All-Moving Fin 2 m | 2 m x 2 m, 35 mm | 160 kg |
| All-Moving Fin 3 m | 3 m x 3 m, 52 mm | 360 kg |

The whole blade turns about its span axis, through the middle of the chord. Its look is the stock
flat panel of the same size turned on edge (the 3 m blade is the 2 m panel scaled up); KSAero has no
meshes of its own yet.

| Part | Flap (chord along the hull x span out) | Mass |
|---|---|---|
| Hinged Flap 10 m | 10 m x 5 m | 2000 kg |
| Hinged Flap 7 m | 7 m x 4 m | 1120 kg |

A hinged flap folds, Starship style, about a hinge line along its root edge, which sits on the hull:
tucked flat against the hull at one end of its travel, standing straight out at the other. The 10 m
flap is the aft pair of a 9 m class belly-flop hull, the 7 m flap the forward pair. Both are the
stock 2 m panel scaled up.

## In game

The fins deflect up to 45 deg at 30 deg/s.

The flaps travel 90 deg at 30 deg/s, a full sweep in 3 s. They are built 60 deg out from tucked,
and that is their zero: deflection runs from -60 (tucked) to +30 (straight out from the hull).
SpaceX publish neither Starship's flap travel nor its rate, so both are estimates from the flight
footage; they are `SurfaceSpecs` in [KSAero/SurfaceSpec.cs](KSAero/SurfaceSpec.cs). The zero is
not mid-travel because the aero mesh is built at zero and only turned after, and stock meshes less of
a flap the nearer it leans to the hull: at 45 deg a 4 m flap on a 9-10 m hull is not meshed at all.

AdvancedFlightComputer flies fins and flaps alike: KSAero registers both with its control-surface
registry, each with its range and rate, and its aero sweep, torque allocator and attitude controller
take them from there. Without AdvancedFlightComputer nothing moves them.

A **KSAero control surfaces** debug window (one slider for all and one per surface, and how long
physics waits for the aero) is in the code but off; set `Mod.ShowFinDebugWindow` to true to build it
in.

Deflections are not saved: a loaded vehicle's fins and flaps start at zero.

### Fitting flaps

Attach a flap to the hull's side like a fin: the editor seats its hinge on the surface. Then turn it
about the surface normal until its chord runs along the hull and it leans towards the leeward side,
the side it folds to. On a belly-flop vehicle that is the side away from the belly, so the flaps of
both sides lean the same way and fold up over the back. A flap on the other side of the hull is the
same part turned half a turn.

### A belly-flop test vehicle

Stock's widest tank is 3 m, and the editor's scale tool goes to 2x, so the largest stock hull is 6 m.
Build a 6 m hull of 3 m tanks scaled 2x, six or seven diameters long, with engines at one end and a nose cone at
the other, and pick a belly. Put a pair of 10 m flaps on the sides near the engines and a pair of 7 m
flaps on the sides near the nose, each pair level with each other, all leaning away from the belly,
and scale all four to about 0.67x to match the hull (the scale tool works on them; scaled to 0.67x
they are a 6.7 x 3.4 m and a 4.7 x 2.7 m flap). Offline, stock meshes 45% of the aft flaps' area and
81% of the forward flaps' on that hull. Flaps at full size on a 6 m hull are meshed too (56% and 64%)
and give more authority than Starship's proportions.

Fly it belly first with AdvancedFlightComputer. At zero every flap stands 60 deg out; aft flaps out
pitch the nose one way and forward flaps out the other, one side out rolls and yaws it.

## How it works

* A fin or flap is one part. The moving piece is a subpart with its own box collider, defined in
  [KSAero/KSAeroParts.xml](KSAero/KSAeroParts.xml). The collider is 10 mm thick, so stock's aero
  mesh always makes it a zero-depth sheet. KSAero knows its surfaces by those subparts' ids, each
  with a `SurfaceSpec`: the hinge axis and pivot in the part's frame (a fin's span axis, part X
  through the origin; a flap's root edge, part Z through the origin), the range and the rate. The
  ids and settings are declared in [KSAero/KSAeroSurfaces.xml](KSAero/KSAeroSurfaces.xml), which
  `SurfaceCatalog` reads once every mod has loaded.

### Surfaces from other mods

Any parts mod can have KSAero move its surfaces, and AFC fly them, with no code and no change to
KSAero: ship a `KSAeroSurfaces.xml` in the mod's folder. KSAero reads one from every enabled mod
(its own first) and logs what it found and any problems. Don't list it in `mod.toml`: the game
itself doesn't read it.

```xml
<KSAeroSurfaces>
  <!-- An all-moving fin: turns about part X through the part origin. -->
  <Fin MaxDeg="45" RateDegS="30">
    <Subpart Id="MyMod_Subpart_FinBlade" />
  </Fin>
  <!-- A hinged flap: folds about part Z through the part origin, from tucked against the hull
       (towards part +Y) to straight out (part -X), built RestFoldDeg out from tucked. -->
  <Flap FoldRangeDeg="90" RestFoldDeg="60" RateDegS="30">
    <Subpart Id="MyMod_Subpart_FlapPort" />
    <Subpart Id="MyMod_Subpart_FlapStarboard" />
  </Flap>
</KSAeroSurfaces>
```

* **Settings.** Every setting is optional and defaults to KSAero's own: fins ±45° at 30°/s; flaps a
  90° fold built 60° out, at 30°/s. A fin's `MinDeg` defaults to −`MaxDeg`.
* **Hinge.** `<Axis X Y Z/>` and `<Pivot X Y Z/>` children give a surface its own hinge in part
  coordinates.
* **Subparts.** An entry's subparts share one spec. List a surface's look subpart beside its
  collider subpart where they are separate.
* **Collider.** Each moving subpart carries a thin box collider, as KSAero's own do. The rest pose
  (0 deflection) must lie inside the range, because every aero mesh is gathered there.
* **Duplicates.** A subpart declared twice keeps its first declaration.

[KSAStarship](../KSAStarship) declares its Starship flaps this way.
* Once a frame, at the start of `PartTree.FlushDirtyDerived` (a Harmony prefix), `SurfaceActuators`
  steps each surface towards its command at the actuator rate and re-poses the moving subparts
  about the hinge, as `KeyframeAnimationModule` poses a subpart with a supplemental rotation. That is
  on the main thread, after the frame has waited for the vehicle solver and before the next solve
  starts, so no physics step sees a half-moved surface. This moves the model and the collider.
* The aero mesh is not rebuilt. `AeroMeshSource.Gather`, which every mesh build starts from, is
  wrapped so the surfaces sit at rest while it runs: every mesh has them at rest, and deflection
  never changes the mesh hash. When `PartTree.AwaitAerodynamics` hands a physics step its mesh,
  `SurfaceAeroPanels` turns each surface's sheet panels in that mesh to its angle, a rigid rotation
  about the hinge computed from the rest geometry (`FinPanelSet`), and makes the surface flow
  recompute.

### Cost and accuracy

Offline, against meshes built by KSA's own `AeroAssembly`:

| Case | Turn the panels + flow + loads | Full re-mesh |
|---|---|---|
| 1 m fin on a 3.7 m hull | 0.26 ms | 7.5 ms |
| 3 m fin on a 1.2 m hull (91 fin panels) | 0.64 ms | 13.4 ms |

The flow and loads are computed every step anyway, so the pose itself adds little; and nothing
blocks physics. Where the mesh resolves the fin (3 m fin, 0.21 m panels) the loads match a full
re-mesh at the same angle within about 1-4%. Where it does not, re-meshing at each angle is noisy
and not even monotonic in the angle, while turning the panels stays linear.

### Fin size

Stock aero sizes its panels from the vehicle (about an eighth of the main body's section) and
loses about half a panel around a sheet's edges. On a 3.7 m launcher (0.65 m panels) a 1 m fin
keeps under half its area in the aero mesh, a 2 m fin a little under half, a 3 m fin about two
thirds; a 1 m fin standing clear of the hull disappears. Size fins to several panel widths.

Flaps lose more near the hull, the more so the nearer they lean to it, which is why they are built
60 deg out. On 6-10 m hulls the flaps keep 45-81% of their area (KSAero.Tests prints the table);
on a 9 m hull's 1.6 m panels that is 9 panels a flap. In the same check, aft flaps out pitch the
hull one way and forward flaps out the other, and one side out rolls and yaws it. Against a full
re-mesh at the same fold the force change from turning the panels points broadly the same way but
differs in size, and at +30 deg the drag part even differs in sign: a re-mesh of a 5 m flap at 1.6 m
panels is coarse, as with the fins above.

### A finer mesh for vehicles with surfaces

Stock meshes a whole vehicle at one panel width, its main section over 8, so a fin or flap cannot be
meshed finer alone. A vehicle that carries a KSAero surface is meshed at 32 panels across instead
(`SurfaceMeshing`: `AeroMeshSource.Gather` marks its shape set, and `AeroAssembly.Build` meshes a marked
one finer, its panel cap raised from 1500 to 24000); every other vehicle is meshed as stock meshes it.
Offline, on the 9 m hull with four flaps, the aft flaps out pitch it this much harder than at stock's
width, with the cost of the mesh build and of one step's flow and loads:

| Panels across | Panels | Aft flaps out, pitch | Build | Flow and loads a step |
|---|---|---|---|---|
| 8 (stock) | 458 | 1.00x | 5 ms | 0.26 ms |
| 12 | 1050 | 1.95x | 9 ms | 0.54 ms |
| 16 | 1590 | 2.16x | 13 ms | 0.77 ms |
| 24 | 3210 | 2.00x | 34 ms | 1.37 ms |

The authority settles from 16 on, so stock's width gives the flaps about half of it. KSAStarship's
flap pairs on 8-10 m hulls pitch 1.4-2.1x harder at 16 than at 8. The area a flap keeps, counted in
nominal panels, is not a fair measure at finer widths; the moment is.

## Tests

```
dotnet run --project KSAero.Tests
```

runs offline checks without launching the game: the fin's turn is bit-for-bit what it was before
flaps; each flap hangs on its hinge and folds from tucked to straight out across its range; its
model, collider and aero panels turn alike in the vehicle frame; and, in meshes built by KSA's own
`AeroAssembly`, a belly-flop hull's flaps are found and steer it. It builds KSAero without
deploying it.

## Build

.NET 10. Game assemblies come from `KsaDir` (default `C:\Program Files\Ahwoo\Games\Kitten Space Agency`, the Ahwoo launcher install).

```
dotnet build KSAero
```

builds and copies `KSAero.dll`, `mod.toml` and `KSAeroParts.xml` into
`Documents\My Games\Kitten Space Agency\mods\KSAero\`. Pass `-p:DeployToMods=false` to skip that.
Enable the mod in the game's mod list (or `manifest.toml`).

The assembly is AnyCPU, so the same `KSAero.dll` loads on Windows, Linux and Apple silicon Macs.
Do not build with `--runtime` or a `PlatformTarget`: that marks it for one architecture, and .NET on
another refuses to load it.

### macOS

Set `USERPROFILE`, which sets where the mod deploys, and `KsaDir`, which locates the game.

```sh
USERPROFILE="$HOME" dotnet build KSAero -p:GenerateLaunchProfile=false -p:KsaDir="$HOME/Applications/Kitten Space Agency.app/Contents/Resources"
```

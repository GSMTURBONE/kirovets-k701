# Kirovets K-701 for BeamNG.drive (0.40.x)

A procedurally built, physics-first mod of the Soviet Kirovets K-701
articulated 4WD tractor (YaMZ-240 V12 diesel, 300 hp, ~12.5 t).

## Install

1. Copy `kirovets_k701.zip` into your BeamNG userfolder `mods/` directory
   (typically `C:\Users\<you>\AppData\Local\BeamNG.drive\0.40\mods`).
2. Launch the game, open the vehicle selector and pick **Kirovets K-701**.

## What is simulated

- **Articulated frame steering** - two half-frames joined at a center pivot
  bearing (yaw-free cross beams), steered by two opposing hydraulic cylinders
  (JBeam hydros on the `steering` input), with bounded beams limiting
  articulation to about 35 degrees per side, like the real machine.
- **YaMZ-240B 22.3 L V12 diesel** - torque curve peaking around 1300 Nm at
  1400 rpm, 300 hp class at 2100 rpm, 650 rpm idle, 2260 rpm rev limiter.
- **16F / 8R transmission** - 8-speed main box x 2-speed range transfer case
  (L/H), final drive reduction folded into the main ratios, dual drive shafts,
  lockable front + rear differentials (open by default, lock them in the
  tunables menu for field work).
- **Dual 30.5R32-class tires all around** - modeled as one wide pressure wheel
  per corner (1.52 m combined tread) with tall sidewalls, 22 psi, agri tread
  coefficient. Two tire + rim meshes per corner are drawn visually.
- **Rigid axles** - no suspension springs, like the real K-700/K-701; the tire
  carcass provides all the compliance. Expect a harsh ride - that is authentic.
- **Coupler-equipped drawbar** at the rear (`k701_drawbar` coupler tag) so it
  can tow trailers/implements that use the coupler system.
- Headlight spotlights, 630 L diesel tank (both side tanks), ~12,500 kg curb
  mass, ~31 km/h top speed, ~2.5 km/h crawling speed in L1.

## Known limitations (v1)

- Visual mesh is procedurally generated (boxes/lathes): recognizable but not
  studio-grade. No textures - flat PBR-ish colors via materials.cs.
- Dual wheels are one physical wheel per corner; the two visual tires share
  the tire node group.
- No custom engine audio yet (vehicle uses no sound sdefs).
- No seat occupant slot, no PTO, no 3-point-hitch hydraulics.
- If the wheels spin backwards when driving forward, change `wheelDir` from
  `1` to `-1` for all four rows in `pressureWheels`.
- If steering is inverted (left/right swapped), swap `inputFactor` between
  the two hydros rows in the `hydros` section.

## File layout

```
vehicles/kirovets_k701/
  kirovets_k701.jbeam   all physics: nodes, beams, triangles, hydros,
                        pressureWheels, powertrain, couplers, spotlights
  k701_body.dae         body meshes (hood, cab, fenders, chassis, ...)
  k701_wheels.dae       tire + rim meshes
  materials.cs          flat-color materials mapped to dae material names
```

## Tuning pointers

- Engine: `powertrain > mainEngine > torque`
- Gearing: `powertrain > gearbox > gearRatios` (final drive folded in)
- Articulation limit: `beamShortBound` / `beamLongBound` of the limit beams
  and the `inLimit` / `outLimit` of the two hydros (35 deg by design)
- Tire grip: `pressureWheels` section (`frictionCoef`, `treadCoef`, `pressurePSI`)

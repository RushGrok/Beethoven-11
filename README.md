# Beethoven 11

Beethoven 11 is a purpose-driven jet engine for a small aircraft that cruises at Mach 2, in the same class of mission as the SR-71.

It starts from the current Beethoven No. 8 engine, the fixed combined assembly [`turbojet_complete_assembly_fixed.stl`](https://github.com/RushGrok/JetEngineDesignProjectOpenSource/blob/main/Hardware/assembly/turbojet_complete_assembly_fixed.stl) in [Beethoven No. 8](https://github.com/RushGrok/JetEngineDesignProjectOpenSource).

The full-size bare casing and the variable convergent-divergent nozzle are in [cad/](cad/). Each part is its own STEP file. The script that builds them is [cad/build_casing_nozzle.py](cad/build_casing_nozzle.py).

## Oil and lubrication system

First CAD pass of the hot-tank dry-sump oil system. Beethoven 11 is single-spool: one main shaft, 9 compressor stages, and 3 turbine stages. The design basis is [docs/Beethoven-11-Oil-System-Proposal.pdf](docs/Beethoven-11-Oil-System-Proposal.pdf). Dimensions below are inches. CAD files are millimetres, Z along the engine, Z = 0 at the casing front face.

The original bare casing is unchanged at [cad/casing_bare.step](cad/casing_bare.step). The oil-port revision is [cad/casing_oil_ports.step](cad/casing_oil_ports.step). The overall assembly is [cad/beethoven11_casing_nozzle_oil.step](cad/beethoven11_casing_nozzle_oil.step). Build script: [cad/build_oil_system.py](cad/build_oil_system.py).

Internal bearing sumps, bearing bores, and the main shaft are not modeled. The three sump stations are external feed, scavenge, and vent interfaces only.

| Part | Files | Key dimensions |
| --- | --- | --- |
| Oil tank | [cad/oil/oil_tank.step](cad/oil/oil_tank.step) | 7.5 US gal hot tank, OD 8.66 in, overall length 30.78 in, mounted at 5.05 o'clock, Z 35.00–65.78 in |
| Pressure pump | [cad/oil/oil_pressure_pump.step](cad/oil/oil_pressure_pump.step) | Gear/gerotor stage, envelope 4.20 × 3.60 × 5.40 in, 12–18 GPM, 45–60 psig, AN-16 inlet, AN-12 outlet |
| Scavenge pump bank | [cad/oil/oil_scavenge_pump_bank.step](cad/oil/oil_scavenge_pump_bank.step) | 4 elements (sumps 1–3 and AGB), envelope 4.40 × 3.80 × 9.20 in, about 3× supply, 4× AN-10 inlets, AN-12 outlet |
| Filter housing | [cad/oil/oil_filter.step](cad/oil/oil_filter.step) | OD 4.50 in, length 9.00 in, 10–15 µm, AN-12 ports, mounted at 6.85 o'clock, Z 29.50 in |
| Fuel-cooled oil cooler | [cad/oil/oil_fcoc.step](cad/oil/oil_fcoc.step) | Shell OD 5.00 in, length 14.00 in, oil AN-12, fuel AN-16, mounted at 7.15 o'clock, Z 44.00–58.00 in |
| Oil manifold | [cad/oil/oil_manifold.step](cad/oil/oil_manifold.step) | Block 8.00 × 2.20 × 2.40 in, AN-12 inlet, 4× AN-8 outlets, at 6.20 o'clock, Z 40.70 in |
| Air-oil separator | [cad/oil/oil_separator.step](cad/oil/oil_separator.step) | OD 5.50 in, height 11.00 in, 5–10 psig breather valve, mounted at 4.40 o'clock, Z 29.00 in |
| Accessory gearbox | [cad/oil/accessory_gearbox.step](cad/oil/accessory_gearbox.step) | Housing 12.00 × 7.50 × 12.50 in at 6 o'clock, Z 15.25–27.75 in, tower-shaft pad OD 6.50 in, bore 4.00 in |
| External oil lines | [cad/oil/oil_lines.step](cad/oil/oil_lines.step) | Rigid feed, scavenge, and vent runs in the lower corridor, all forward of Z 114.5 in. AN-6 vent 0.375 in OD, AN-8 feed 0.500 in, AN-10 scavenge 0.625 in, AN-12 0.750 in, AN-16 gravity feed 1.000 in |
| Casing oil-port revision | [cad/casing_oil_ports.step](cad/casing_oil_ports.step) | Front sump bosses at Z 6.40 / 7.00 / 7.60 in, mid sump at Z 81.50 / 83.00 / 84.50 in, aft sump at Z 110.60 / 112.00 / 113.20 in. Feed AN-8 at 5.45 o'clock, scavenge AN-10 at 6.00, vent AN-6 at 6.55. Tower-shaft pad at Z 18.50 in, 6 o'clock |

Renders: [iso](cad/renders/iso.png), [side](cad/renders/side.png), [underside oil corridor](cad/renders/underside_oil_corridor.png).

The six stage-4 bleed tubes are represented only as keep-out cylinders, clocked at 2, 3, 4, 8, 9, and 10 o'clock from Z 42 to 114 in, so the 4–8 o'clock oil corridor stays open. Oil lines clear those keep-outs by 4.32 in and clear the bare casing wall by 0.24 in.

The December 29 change list, including the call decisions, is [Beethoven-11-change-list.txt](Beethoven-11-change-list.txt). The earlier list is [beethoven_11_improvements.txt](beethoven_11_improvements.txt).

## Planned changes

1. Keep variable stators on the front three compressor stages, driven by one actuator, and make the stage 4 and stage 5 stators fixed.
2. Replace the convergent petal nozzle with a variable convergent-divergent nozzle, so the exhaust can leave faster than sound.
3. Add a Mach 2 inlet ahead of the compressor, a translating spike or a translating ramp, with spill or bypass doors.
4. Keep the revised afterburner, and check that its spray bars and igniters are complete and clear of the new nozzle.
5. Keep the outside bypass, and clean up the tube routing after the stage 4 and stage 5 stator controls are removed.

Beethoven 5, a jet engine whose purpose is to supply electricity, is separate and is not part of this repository.

Beethoven No. 8 on GitHub is unchanged.

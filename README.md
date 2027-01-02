# Beethoven 11

Beethoven 11 is a purpose-driven jet engine for a small aircraft that cruises at Mach 2, in the same class of mission as the SR-71.

It starts from the current Beethoven No. 8 engine, the fixed combined assembly [`turbojet_complete_assembly_fixed.stl`](https://github.com/RushGrok/JetEngineDesignProjectOpenSource/blob/main/Hardware/assembly/turbojet_complete_assembly_fixed.stl) in [Beethoven No. 8](https://github.com/RushGrok/JetEngineDesignProjectOpenSource).

The full-size bare casing and the variable convergent-divergent nozzle are in [cad/](cad/). Each part is its own STEP file. The script that builds them is [cad/build_casing_nozzle.py](cad/build_casing_nozzle.py).

The December 29 change list, including the call decisions, is [Beethoven-11-change-list.txt](Beethoven-11-change-list.txt). The earlier list is [beethoven_11_improvements.txt](beethoven_11_improvements.txt).

## Planned changes

1. Keep variable stators on the front three compressor stages, driven by one actuator, and make the stage 4 and stage 5 stators fixed.
2. Replace the convergent petal nozzle with a variable convergent-divergent nozzle, so the exhaust can leave faster than sound.
3. Add a Mach 2 inlet ahead of the compressor, a translating spike or a translating ramp, with spill or bypass doors.
4. Keep the revised afterburner, and check that its spray bars and igniters are complete and clear of the new nozzle.
5. Keep the outside bypass, and clean up the tube routing after the stage 4 and stage 5 stator controls are removed.

Beethoven 5, a jet engine whose purpose is to supply electricity, is separate and is not part of this repository.

Beethoven No. 8 on GitHub is unchanged.

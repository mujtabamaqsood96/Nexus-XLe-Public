# FPGA simulation

`rtl/detector/` contains the QVGA tracker and completed-frame decoder. `rtl/reflex/` contains the command arbiter, packet handling and the logic that takes bus ownership and holds joint position. `sim/replay/` contains the saved command ROM, simulated servo endpoints and the replay testbench.

Run these from the repository root with Questa `qrun` on your path. The replay uses a 24 MHz clock and may take several minutes. Both simulations run entirely in software.

```sh
qrun -clean -f fpga/sim/detector_faults.f
qrun -clean -f fpga/sim/replay.f
```

The detector fault test prints `PASS autonomous frame capture` after testing overflow, an incomplete raster, a replay overrun and recovery. The replay test prints `PASS shutdown_hold` after testing the 792-goal clear control, timely hold takeover, a nine-frame detection gap, retained hold after shutdown, and the guarded resume. It injects detector events at the arbiter input. The separate [camera-backed trace](../evidence/README.md) supplies the live detector-to-command evidence.

The command files use paths relative to the repository root. The simulation export retains the original replay behavior and adapts the memory-file paths for a portable checkout. It covers RTL verification. A board build also requires the applicable camera interfaces, clocks and constraints.

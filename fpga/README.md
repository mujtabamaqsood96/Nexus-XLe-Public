# FPGA simulation

`rtl/detector/` contains the QVGA tracker and completed-frame decoder. `rtl/reflex/` contains the command arbiter, packet handling and the logic that takes bus ownership and holds joint position. `sim/replay/` contains the saved command ROM, simulated servo endpoints and the replay testbench.

## Run the testbenches

You need a working Siemens Questa installation with `qrun` on your shell path and an available simulator licence. Start in the repository root. Run each command to completion before starting the next so a single licence seat and the `qrun.out/` directory are available. The replay uses a 24 MHz clock and may take several minutes. Both simulations run entirely in software.

```sh
qrun -clean -f fpga/sim/detector_faults.f
qrun -clean -f fpga/sim/replay.f
```

| Command file | What it exercises | Success message |
| --- | --- | --- |
| [`detector_faults.f`](sim/detector_faults.f) | Valid capture, overflow, incomplete raster, replay overrun and recovery | `PASS autonomous frame capture` |
| [`replay.f`](sim/replay.f) | A 792-goal clear control across two buses, hold takeover, tolerance of a nine-frame detection gap, hold after replay and guarded resume | `PASS shutdown_hold` |

The replay fixture injects detector events at the arbiter input. The [board results](../docs/reproduce-results.md) use separate traces to test the camera-backed path and the stored-frame path. If Questa reports a missing source or memory file, confirm the current directory is the repository root. A licence error before simulation starts is a tool setup failure. An assertion error after simulation starts is a fixture result.

## Follow the RTL

| Stage | Entry point |
| --- | --- |
| Track candidate regions as pixels arrive | [`marker_run_tracker_qvga.v`](rtl/detector/marker_run_tracker_qvga.v) |
| Sample the completed frame and recognize the marker | [`symbol_stream_qvga.v`](rtl/detector/symbol_stream_qvga.v) |
| Select the active command source and enforce hold/recovery logic | [`reflex_ctrl.v`](rtl/reflex/reflex_ctrl.v) |
| Serialize the servo packets | [`scs_packet_writer.v`](rtl/reflex/scs_packet_writer.v) |
| Exercise the saved goals with simulated servo replies | [`tb.sv`](sim/replay/tb.sv) |

The command files use paths relative to the repository root. The simulation export retains the original replay behavior and adapts the memory-file paths for a portable checkout. It covers RTL verification. A board build also requires the applicable camera interfaces, clocks and constraints.

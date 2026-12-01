-sv
+incdir+fpga/rtl/reflex
fpga/rtl/reflex/uart_rx_simple.v
fpga/rtl/reflex/uart_tx_simple.v
fpga/rtl/reflex/host_watchdog.v
fpga/rtl/reflex/host_iface.v
fpga/rtl/reflex/step3_reflex_rule_draft.v
fpga/rtl/reflex/reflex_ctrl.v
fpga/rtl/reflex/arm_fanout.v
fpga/rtl/reflex/scs_packet_rx.v
fpga/rtl/reflex/scs_packet_writer.v
fpga/rtl/reflex/scs_master_core.v
fpga/rtl/reflex/scs_master_top_split.v
fpga/rtl/reflex/scs_dual_bus.v
fpga/rtl/reflex/step3_bridge_top.v
fpga/rtl/reflex/autonomous_avoid_engine.v
fpga/rtl/reflex/autonomous_avoid_path.v
fpga/rtl/reflex/autonomous_avoid_selector.v
fpga/rtl/reflex/autonomous_avoid_profile.v
fpga/sim/replay/replay_io.v
fpga/sim/replay/bench_core.v
fpga/sim/replay/timing_uart.v
fpga/sim/replay/tb.sv
-top fast_pause_analyser_tb
-do "run -all"
-do "quit"

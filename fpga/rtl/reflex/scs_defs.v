// scs_defs.v - SCServo protocol instruction and special ID constants (renamed from .vh for Radiant tool compatibility)
`ifndef SCS_DEFS_VH
`define SCS_DEFS_VH

`define SCS_INST_PING        8'h01
`define SCS_INST_READ        8'h02
`define SCS_INST_WRITE       8'h03
`define SCS_INST_REG_WRITE   8'h04
`define SCS_INST_ACTION      8'h05
`define SCS_INST_RECOVERY    8'h06
`define SCS_INST_RESET       8'h0A
`define SCS_INST_SYNC_READ   8'h82
`define SCS_INST_SYNC_WRITE  8'h83

`define SCS_BROADCAST_ID     8'hFE

`endif // SCS_DEFS_VH
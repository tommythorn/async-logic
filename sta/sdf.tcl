# NETLIST, LIB, SDF [, SPEF]: write delays for gate-level simulation
read_liberty $::env(LIB)
read_verilog $::env(NETLIST)
link_design tt_um_tommythorn_async_logic
if {[info exists ::env(SPEF)] && $::env(SPEF) ne ""} { read_spef $::env(SPEF) }
write_sdf -no_timestamp $::env(SDF)

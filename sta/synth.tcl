# yosys -c sta/synth.tcl     (from the repo root)
# Approximates librelane's synthesis; used for sizing before there is a layout.
yosys -import
set lib $::env(LIB_TT)
read_liberty -lib -ignore_miss_func $lib
read_verilog -sv -I$::env(SRC) $::env(SRC)/project.v $::env(SRC)/cells.v $::env(SRC)/tokenflow.v $::env(SRC)/loops.v
if {[info exists ::env(CHPARAM)]} { chparam {*}$::env(CHPARAM) $::env(MODULE) }
synth -flatten -top tt_um_tommythorn_async_logic
dfflibmap -liberty $lib
abc -liberty $lib -D 2000
hilomap -hicell sg13cmos5l_tiehi L_HI -locell sg13cmos5l_tielo L_LO
opt_clean -purge
stat -liberty $lib
write_verilog -noattr -noexpr -nohex -nodec $::env(OUT)

# The flow's own timing has nothing to say here: the chip has no clock tree for it
# to build, and a path from pin to pin runs through handshakes that take as long
# as they take.  Keep its load, slew and fanout rules; drop its timing.  What must
# hold is checked by sta/check.py and sta/loops.py.
source $::env(SCRIPTS_DIR)/base.sdc
set_false_path -from [all_inputs]
set_false_path -to [all_outputs]

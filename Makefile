# make test      every simulation (needs iverilog)
# make proof     every proof      (needs yosys + z3, see README)
# make mutants   break the design on purpose and check the tests notice
# make all       all of the above
#
# make sim | sim-vote | sim-fpga         one simulation at a time
# make formal | formal-vote | formal-gen | equiv     one proof at a time
# make gen       regenerate rtl/gen and formal/gen from layouts/*.json
# make wave      core simulation, plus build/interlocking.vcd for GTKWave
# make synth     size of one core and of the voted system
YOSYS ?= $(shell command -v yosys || command -v yowasp-yosys)
LIB    = rtl/sync_2ff.v rtl/point_ctrl.v rtl/route_ctrl.v
CORE   = $(LIB) rtl/interlocking_top.v
VOTED  = $(CORE) rtl/vote_2oo3.v rtl/interlocking_2oo3.v
IV     = iverilog -g2005-sv -Wall -Wno-timescale
export YOSYS

.PHONY: all test proof sim wave sim-vote sim-fpga formal formal-vote formal-gen equiv gen mutants synth clean
all: test proof mutants
test: sim sim-vote sim-fpga
proof: formal formal-vote formal-gen equiv

build:
	@mkdir -p build

sim: | build
	$(IV) -o build/sim $(CORE) tb/tb_interlocking.v
	vvp -n build/sim
wave: sim
	vvp -n build/sim +vcd > /dev/null
sim-vote: | build
	$(IV) -o build/sim_vote $(VOTED) tb/tb_2oo3.v
	vvp -n build/sim_vote
sim-fpga: | build
	$(IV) -o build/sim_fpga $(VOTED) fpga/fpga_top.v tb/tb_fpga.v
	vvp -n build/sim_fpga

formal: | build
	./formal/prove.sh interlocking_top 24 $(CORE)
formal-vote: | build
	./formal/prove.sh vote_2oo3 8 rtl/vote_2oo3.v
formal-gen: gen | build
	./formal/prove.sh crossing 24 $(LIB) rtl/gen/crossing.v
	./formal/prove.sh three_line 24 $(LIB) rtl/gen/three_line.v
equiv: gen | build
	./formal/equiv.sh

gen:
	python3 tools/gen_station.py layouts/*.json

mutants: | build
	./tb/mutants.sh

synth: | build
	@$(YOSYS) -p "read_verilog $(CORE); synth -flatten -top interlocking_top; stat" | grep -E "===|cells" | tail -2
	@$(YOSYS) -p "read_verilog $(VOTED); synth -flatten -top interlocking_2oo3; stat" | grep -E "===|cells" | tail -2

clean:
	rm -rf build

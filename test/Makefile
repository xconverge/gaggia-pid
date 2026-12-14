CXX ?= c++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wno-unused-parameter

SCENARIOS = settings heatup warmstart shot noboost backtoback steam runaway \
            sensorfault autotune ota
BUILD = build
SKETCH = ../project/project.ino ../project/PidController.h \
         ../project/RelayAutotune.h

.PHONY: test clean

test: $(BUILD)/sim
	@fail=0; for s in $(SCENARIOS); do \
	  echo "== $$s"; $(BUILD)/sim $$s || fail=1; \
	done; \
	if [ $$fail = 0 ]; then echo "All scenarios passed"; \
	else echo "FAILURES"; fi; exit $$fail

# The sketch is copied next to the test secrets.h so a real
# project/secrets.h is never picked up.
$(BUILD)/sim: sim.cpp secrets.h $(wildcard stubs/*.h) $(SKETCH)
	rm -rf $(BUILD)/src
	mkdir -p $(BUILD)/src
	cp $(SKETCH) secrets.h $(BUILD)/src/
	$(CXX) $(CXXFLAGS) -I stubs -I $(BUILD)/src sim.cpp -o $@

clean:
	rm -rf $(BUILD)

CXX = g++
CXXFLAGS = -std=c++17 -O2 -Wall -Wextra
INCLUDES = -I sim/include -I sim/src/controllers

SIM_SRCS = sim/src/vehicle.cpp sim/src/track.cpp sim/src/simulation.cpp \
           sim/src/controllers/pid_controller.cpp \
           sim/src/controllers/pure_pursuit.cpp \
           sim/src/controllers/stanley_controller.cpp \
           sim/src/controllers/mpc_controller.cpp

BUILD_DIR = sim/build

.PHONY: all clean run serve wasm

all: $(BUILD_DIR)/sim_runner

$(BUILD_DIR)/sim_runner: $(SIM_SRCS) sim/src/main.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(SIM_SRCS) sim/src/main.cpp -o $@

run: $(BUILD_DIR)/sim_runner
	./$(BUILD_DIR)/sim_runner

serve:
	@echo "Starting web server at http://localhost:8000"
	@cd web && python3 -m http.server 8000

wasm:
	@mkdir -p $(BUILD_DIR)
	emcc $(CXXFLAGS) $(INCLUDES) $(SIM_SRCS) sim/src/wasm_bindings.cpp \
		-s EXPORTED_RUNTIME_METHODS='["ccall","cwrap"]' \
		-s MODULARIZE=1 -s EXPORT_NAME='SimModule' \
		-s ALLOW_MEMORY_GROWTH=1 \
		-s EXPORTED_FUNCTIONS='["_sim_init","_sim_step","_sim_get_track","_sim_get_track_width","_sim_is_finished","_malloc","_free"]' \
		-o web/sim_wasm.js

clean:
	rm -rf $(BUILD_DIR)
	rm -f web/sim_wasm.js web/sim_wasm.wasm

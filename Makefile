CC      := gcc
CFLAGS  := -O2 -std=c99 -fno-fast-math -ffp-contract=off -fexcess-precision=standard \
           -Wall -Wextra -Werror -Isrc -MMD -MP
LDFLAGS := -lm


BUILD_DIR := build
DETM_DIR    := vendor/musl_libm
DETM_SRCS   := $(wildcard $(DETM_DIR)/*.c)
DETM_OBJS   := $(patsubst $(DETM_DIR)/%.c,$(BUILD_DIR)/detm/%.o,$(DETM_SRCS))
DETM_LIB    := $(BUILD_DIR)/libdetm.a
DETM_CFLAGS := -O2 -std=c99 -fno-fast-math -ffp-contract=off -fexcess-precision=standard -D_GNU_SOURCE -I$(DETM_DIR) -include $(DETM_DIR)/detm_pre.h

EMCC         := emcc
WASM_CFLAGS  := -O2 -std=c99 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror -Isrc
WASM_LDFLAGS := -sMODULARIZE=1 -sEXPORT_ES6=1 -sENVIRONMENT=web,node \
  -sINITIAL_MEMORY=33554432 -sALLOW_MEMORY_GROWTH=0 \
  -sEXPORTED_RUNTIME_METHODS='["HEAPF64","HEAPF32"]'
WASM_OUT     := web/engine_core.mjs

CORE_SRCS := \
	src/core_pipe1d.c \
	src/core_thermo.c \
	src/core_comb.c \
	src/core_ht.c \
	src/core_cyl0d.c \
	src/core_turbo.c \
	src/core_valve_kin.c \
	src/core_kin.c \
	src/core_ecu.c \
	src/core_env_clock.c \
	src/core_trigger_wheel.c \
	src/core_flywheel_starter.c \
	src/core_pulley_damper.c \
	src/core_timing_drive.c \
	src/core_elec_power.c \
	src/core_elec_signal.c \
	src/core_ignition.c \
	src/core_fuel_delivery.c \
	src/core_combustion.c \
	src/core_intake_air.c \
	src/core_exhaust_turbo.c \
	src/core_piston_ring.c \
	src/core_pcv_ac.c \
	src/core_oil.c \
	src/core_oil_circuit.c \
	src/core_bearing.c \
	src/core_cooling.c \
	src/core_block_head.c \
	src/core_balance_mount.c \
	src/core_smoke_emissions.c \
	src/core_harness.c \
	src/core_ecu_foundation.c \
	src/core_ecu_control.c \
	src/core_engine_profile.c \
	src/sil_bus.c \
	src/sil_registry.c src/sil_faults.c \
	src/sensor/sensor_core.c \
	src/actuator/actuator_core.c \
	src/sim_orchestrator.c

WASM_SRCS := $(CORE_SRCS) src/wasm_bridge.c

CORE_OBJS := $(patsubst src/%.c,$(BUILD_DIR)/%.o,$(CORE_SRCS))
TEST_P_BIN  := $(BUILD_DIR)/test_p_series
TEST_T_BIN  := $(BUILD_DIR)/test_t_series
TEST_K_BIN  := $(BUILD_DIR)/test_k_series
TEST_E_BIN  := $(BUILD_DIR)/test_e_series
TEST_3A_BIN := $(BUILD_DIR)/test_coupled_3a
TEST_4A_BIN := $(BUILD_DIR)/test_universal_4a
TEST_4B_BIN := $(BUILD_DIR)/test_sil_4b
TEST_5C_BIN := $(BUILD_DIR)/test_phase5c_closed_loop
TEST_WSA_BIN := $(BUILD_DIR)/test_workstream_a
TEST_BM_BIN := $(BUILD_DIR)/test_balance_mount
TEST_M2_BIN := $(BUILD_DIR)/test_m2_engine_spec
TEST_M3_BIN := $(BUILD_DIR)/test_m3_state_purity
TEST_M8_BIN := $(BUILD_DIR)/test_m8_clock_replay
SERVER_BIN  := $(BUILD_DIR)/engine_ws_server
TEST_P_OBJ  := $(BUILD_DIR)/test_p_series.o
TEST_T_OBJ  := $(BUILD_DIR)/test_t_series.o
TEST_K_OBJ  := $(BUILD_DIR)/test_k_series.o
TEST_E_OBJ  := $(BUILD_DIR)/test_e_series.o
TEST_3A_OBJ := $(BUILD_DIR)/test_coupled_3a.o
TEST_4A_OBJ := $(BUILD_DIR)/test_universal_4a.o
TEST_4B_OBJ := $(BUILD_DIR)/test_sil_4b.o
TEST_5C_OBJ := $(BUILD_DIR)/test_phase5c_closed_loop.o
TEST_WSA_OBJ := $(BUILD_DIR)/test_workstream_a.o
TEST_BM_OBJ := $(BUILD_DIR)/test_balance_mount.o
TEST_M2_OBJ := $(BUILD_DIR)/test_m2_engine_spec.o
TEST_M3_OBJ := $(BUILD_DIR)/test_m3_state_purity.o
TEST_M8_OBJ := $(BUILD_DIR)/test_m8_clock_replay.o
BRIDGE_OBJ  := $(BUILD_DIR)/wasm_bridge.o
SERVER_OBJ  := $(BUILD_DIR)/native_ws_server.o
DEPS        := $(CORE_OBJS:.o=.d) $(TEST_P_OBJ:.o=.d) $(TEST_T_OBJ:.o=.d) $(TEST_K_OBJ:.o=.d) $(TEST_E_OBJ:.o=.d) $(TEST_3A_OBJ:.o=.d) $(TEST_4A_OBJ:.o=.d) $(TEST_4B_OBJ:.o=.d) $(TEST_5C_OBJ:.o=.d) $(TEST_WSA_OBJ:.o=.d) $(TEST_BM_OBJ:.o=.d) $(TEST_M2_OBJ:.o=.d) $(TEST_M3_OBJ:.o=.d) $(TEST_M8_OBJ:.o=.d) $(M1_UNIT_OBJS:.o=.d)

M1_UNIT_NAMES := \
	test_actuator_4c \
	test_block_head \
	test_combustion \
	test_cooling \
	test_ecu_control \
	test_ecu_foundation \
	test_elec_power \
	test_elec_signal \
	test_env_clock \
	test_exhaust_turbo \
	test_faults_4e \
	test_flywheel_starter \
	test_fuel_delivery \
	test_harness \
	test_ignition \
	test_intake_air \
	test_mech_5a \
	test_oil_bearing_5b \
	test_oil_circuit \
	test_pcv_ac \
	test_piston_ring \
	test_pulley_damper \
	test_smoke_emissions \
	test_timing_drive \
	test_trigger_wheel \
	test_m1_coverage \
	test_dbw_m10 \
	test_m10_stage2 \
	test_m10_realism

M1_UNIT_OBJS := $(patsubst %,$(BUILD_DIR)/%.o,$(M1_UNIT_NAMES))
M1_UNIT_BINS := $(patsubst %,$(BUILD_DIR)/%,$(M1_UNIT_NAMES))
ACTUATOR_OBJ := $(BUILD_DIR)/actuator/actuator_core.o

.PHONY: all test test_ke test_3a test_4a test_4b test_5c test_ws_a test_ws_b server test_server audit wasm test_wasm clean test_audio test_m1_units test_m1_all test_m2_c test_m2 test_m2_all test_m3_c test_m3 test_m3_all test_m4_m5 test_m5_all test_m6 test_factory test_m6_all test_m7 test_m7_all test_m8_c test_m8 test_m8_all

all: $(TEST_P_BIN) $(TEST_T_BIN) $(TEST_K_BIN) $(TEST_E_BIN) $(TEST_3A_BIN) $(TEST_4A_BIN) $(TEST_4B_BIN) $(TEST_5C_BIN) $(TEST_M2_BIN) $(TEST_M3_BIN) $(TEST_M8_BIN)

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.c | $(BUILD_DIR)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/detm/%.o: $(DETM_DIR)/%.c | $(BUILD_DIR)
	@mkdir -p $(dir $@)
	$(CC) $(DETM_CFLAGS) -c $< -o $@

$(DETM_LIB): $(DETM_OBJS)
	ar rcs $@ $^

$(TEST_P_OBJ): tests/test_p_series.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_T_OBJ): tests/test_t_series.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_K_OBJ): tests/test_k_series.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_E_OBJ): tests/test_e_series.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_3A_OBJ): tests/test_coupled_3a.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_4A_OBJ): tests/test_universal_4a.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_4B_OBJ): tests/test_sil_4b.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_5C_OBJ): tests/test_phase5c_closed_loop.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_WSA_OBJ): tests/test_workstream_a.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_BM_OBJ): tests/test_balance_mount.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_M2_OBJ): tests/test_m2_engine_spec.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_M3_OBJ): tests/test_m3_state_purity.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_P_BIN): $(CORE_OBJS) $(TEST_P_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_T_BIN): $(CORE_OBJS) $(TEST_T_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_K_BIN): $(CORE_OBJS) $(TEST_K_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_E_BIN): $(CORE_OBJS) $(TEST_E_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_3A_BIN): $(CORE_OBJS) $(TEST_3A_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_4A_BIN): $(CORE_OBJS) $(TEST_4A_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_4B_BIN): $(CORE_OBJS) $(TEST_4B_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_5C_BIN): $(CORE_OBJS) $(TEST_5C_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_WSA_BIN): $(CORE_OBJS) $(TEST_WSA_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_BM_BIN): $(CORE_OBJS) $(TEST_BM_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_M2_BIN): $(CORE_OBJS) $(TEST_M2_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_M3_BIN): $(CORE_OBJS) $(TEST_M3_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(TEST_M8_OBJ): tests/test_m8_clock_replay.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST_M8_BIN): $(CORE_OBJS) $(TEST_M8_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)


$(SERVER_BIN): $(CORE_OBJS) $(BRIDGE_OBJ) $(SERVER_OBJ) $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

server: $(SERVER_BIN)
	@cp $(SERVER_BIN) /tmp/engine_ws_server && chmod +x /tmp/engine_ws_server
	@echo "Native ARM64 Server ready: /tmp/engine_ws_server (or ./$(SERVER_BIN))"

test_server: server
	node tests/test_native_ws.mjs /tmp/engine_ws_server

test_ws_b: server wasm
	node tests/test_ws_wasm_parity.mjs /tmp/engine_ws_server

test_5c: $(TEST_5C_BIN)
	@if [ -x ./$(TEST_5C_BIN) ]; then \
		./$(TEST_5C_BIN); \
	else \
		cp $(TEST_5C_BIN) /tmp/test_phase5c_closed_loop && chmod +x /tmp/test_phase5c_closed_loop && \
		/tmp/test_phase5c_closed_loop; \
	fi

test_ws_a: $(TEST_WSA_BIN)
	@if [ -x ./$(TEST_WSA_BIN) ]; then \
		./$(TEST_WSA_BIN); \
	else \
		cp $(TEST_WSA_BIN) /tmp/test_workstream_a && chmod +x /tmp/test_workstream_a && \
		/tmp/test_workstream_a; \
	fi

test_3a: $(TEST_3A_BIN)
	@if [ -x ./$(TEST_3A_BIN) ]; then \
		./$(TEST_3A_BIN); \
	else \
		cp $(TEST_3A_BIN) /tmp/test_coupled_3a && chmod +x /tmp/test_coupled_3a && \
		/tmp/test_coupled_3a; \
	fi

test_4a: $(TEST_4A_BIN)
	@if [ -x ./$(TEST_4A_BIN) ]; then \
		./$(TEST_4A_BIN); \
	else \
		cp $(TEST_4A_BIN) /tmp/test_universal_4a && chmod +x /tmp/test_universal_4a && \
		/tmp/test_universal_4a; \
	fi

test_4b: $(TEST_4B_BIN)
	@if [ -x ./$(TEST_4B_BIN) ]; then \
		./$(TEST_4B_BIN); \
	else \
		cp $(TEST_4B_BIN) /tmp/test_sil_4b && chmod +x /tmp/test_sil_4b && \
		/tmp/test_sil_4b; \
	fi

test_ke: $(TEST_K_BIN) $(TEST_E_BIN)
	@status=0; \
	echo "=== Running K-Series (Workstream C) ==="; \
	if [ -x ./$(TEST_K_BIN) ]; then \
		./$(TEST_K_BIN) --json verification/k_results_c99.json || status=$$?; \
	else \
		cp $(TEST_K_BIN) /tmp/test_k_series && chmod +x /tmp/test_k_series && \
		/tmp/test_k_series --json verification/k_results_c99.json || status=$$?; \
	fi; \
	echo ""; \
	echo "=== Running E-Series (Workstream D) ==="; \
	if [ -x ./$(TEST_E_BIN) ]; then \
		./$(TEST_E_BIN) --json verification/e_results_c99.json || status=$$?; \
	else \
		cp $(TEST_E_BIN) /tmp/test_e_series && chmod +x /tmp/test_e_series && \
		/tmp/test_e_series --json verification/e_results_c99.json || status=$$?; \
	fi; \
	exit $$status

test: all
	@status=0; \
	echo "=== Running P-Series (Workstream A) ==="; \
	if [ -x ./$(TEST_P_BIN) ]; then \
		./$(TEST_P_BIN) --json verification/p_results_c99.json || status=$$?; \
	else \
		cp $(TEST_P_BIN) /tmp/test_p_series && chmod +x /tmp/test_p_series && \
		/tmp/test_p_series --json verification/p_results_c99.json || status=$$?; \
	fi; \
	echo ""; \
	echo "=== Running T-Series (Workstream B) ==="; \
	if [ -x ./$(TEST_T_BIN) ]; then \
		./$(TEST_T_BIN) --json verification/t_results_c99.json || status=$$?; \
	else \
		cp $(TEST_T_BIN) /tmp/test_t_series && chmod +x /tmp/test_t_series && \
		/tmp/test_t_series --json verification/t_results_c99.json || status=$$?; \
	fi; \
	echo ""; \
	echo "=== Running K-Series (Workstream C) ==="; \
	if [ -x ./$(TEST_K_BIN) ]; then \
		./$(TEST_K_BIN) --json verification/k_results_c99.json || status=$$?; \
	else \
		cp $(TEST_K_BIN) /tmp/test_k_series && chmod +x /tmp/test_k_series && \
		/tmp/test_k_series --json verification/k_results_c99.json || status=$$?; \
	fi; \
	echo ""; \
	echo "=== Running E-Series (Workstream D) ==="; \
	if [ -x ./$(TEST_E_BIN) ]; then \
		./$(TEST_E_BIN) --json verification/e_results_c99.json || status=$$?; \
	else \
		cp $(TEST_E_BIN) /tmp/test_e_series && chmod +x /tmp/test_e_series && \
		/tmp/test_e_series --json verification/e_results_c99.json || status=$$?; \
	fi; \
	exit $$status

wasm: $(WASM_OUT)

$(WASM_OUT): $(WASM_SRCS) $(wildcard src/*.h src/sensor/*.h src/actuator/*.h)
	@mkdir -p web
	$(EMCC) $(WASM_CFLAGS) $(WASM_SRCS) $(WASM_LDFLAGS) -o $@

test_wasm: wasm
	node tests/test_wasm_determinism.mjs

audit:
	@echo "=== Zero-malloc audit in src/core_*, src/sim_orchestrator.*, src/wasm_bridge.c, src/sil_*, src/sensor/*, src/actuator/* ==="
	@if grep -rnE '\b(malloc|calloc|realloc|free)[[:space:]]*\(' src/core_* src/sim_orchestrator.* src/wasm_bridge.c src/native_ws_server.c src/sil_* src/sensor/* src/actuator/*; then \
		echo "AUDIT FAIL: dynamic memory symbol found in core"; exit 1; \
	fi
	@echo "Zero-malloc audit PASS (0 occurrences)"
	@echo "=== Float64 / compiler flag determinism audit ==="
	@grep -q -- 'CFLAGS.*-fno-fast-math' Makefile
	@grep -q -- 'CFLAGS.*-ffp-contract=off' Makefile
	@grep -q -- 'WASM_CFLAGS.*-fno-fast-math' Makefile
	@grep -q -- 'WASM_CFLAGS.*-ffp-contract=off' Makefile
	@echo "Determinism flag audit PASS"

clean:
	rm -rf $(BUILD_DIR)

-include $(DEPS)

.PHONY: test_geom
test_geom: wasm
	node tests/test_geom_physics_layer.mjs

.PHONY: test_wave
test_wave: server wasm
	node tests/test_1d_wave_vis.mjs /tmp/engine_ws_server

.PHONY: test_balance test_balance_mount
test_balance_mount: $(TEST_BM_BIN)
	@if [ -x ./$(TEST_BM_BIN) ]; then \
		./$(TEST_BM_BIN); \
	else \
		cp $(TEST_BM_BIN) /tmp/test_balance_mount && chmod +x /tmp/test_balance_mount && \
		/tmp/test_balance_mount; \
	fi

test_balance: test_balance_mount

$(M1_UNIT_OBJS): $(BUILD_DIR)/%.o: tests/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(M1_UNIT_BINS): $(BUILD_DIR)/%: $(CORE_OBJS) $(BUILD_DIR)/%.o $(DETM_LIB)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

test_m1_units: $(M1_UNIT_BINS)
	@passed=0; total=0; status=0; \
	for bin in $(M1_UNIT_BINS); do \
		total=$$((total + 1)); \
		name=$$(basename $$bin); \
		echo "=== Running $$name ==="; \
		if [ -x "./$$bin" ]; then \
			if "./$$bin"; then passed=$$((passed + 1)); else status=1; fi; \
		else \
			cp "$$bin" "/tmp/$$name" && chmod +x "/tmp/$$name"; \
			if "/tmp/$$name"; then passed=$$((passed + 1)); else status=1; fi; \
		fi; \
	done; \
	echo ""; \
	echo "M1 Unit Suite Summary: $$passed/$$total PASS"; \
	exit $$status

test_audio: wasm
	node tests/test_audio_3b.mjs

test_m2_c: $(TEST_M2_BIN)
	@if [ -x ./$(TEST_M2_BIN) ]; then \
		./$(TEST_M2_BIN); \
	else \
		cp $(TEST_M2_BIN) /tmp/test_m2_engine_spec && chmod +x /tmp/test_m2_engine_spec && \
		/tmp/test_m2_engine_spec; \
	fi

test_m2: test_m2_c server wasm
	node tests/test_m2_spec_pipeline.mjs /tmp/engine_ws_server

test_m3_c: $(TEST_M3_BIN)
	@if [ -x ./$(TEST_M3_BIN) ]; then \
		./$(TEST_M3_BIN); \
	else \
		cp $(TEST_M3_BIN) /tmp/test_m3_state_purity && chmod +x /tmp/test_m3_state_purity && \
		/tmp/test_m3_state_purity; \
	fi

test_m3: test_m3_c server wasm
	node tests/test_m3_state_contract.mjs /tmp/engine_ws_server

test_m1_all: all server wasm
	$(MAKE) audit
	$(MAKE) test
	$(MAKE) test_3a test_4a test_4b test_5c test_ws_a test_balance_mount
	$(MAKE) test_m1_units
	$(MAKE) test_wasm test_server test_ws_b test_geom test_wave test_audio
	$(MAKE) test_m2
	python3 verification/verify_phase3_5c.py

test_m2_all: test_m1_all

test_m3_all: test_m2_all test_m3

test_m4_m5: wasm
	node --expose-gc tests/test_m4_m5_geometry_registry.mjs

test_m5_all: test_m3_all test_m4_m5

test_m6: wasm
	node --expose-gc tests/test_m6_cad_pipeline.mjs

test_factory:
	node web/factory/tests/test_factory_gate.mjs

test_m6_all: test_m5_all test_m6 test_factory

test_m7: wasm
	node --expose-gc tests/test_render_zero_physics.mjs

test_m7_all: test_m6_all test_m7

test_m8_c: $(TEST_M8_BIN)
	@if [ -x ./$(TEST_M8_BIN) ]; then \
		./$(TEST_M8_BIN); \
	else \
		cp $(TEST_M8_BIN) /tmp/test_m8_clock_replay && chmod +x /tmp/test_m8_clock_replay && \
		/tmp/test_m8_clock_replay; \
	fi

test_m8: test_m8_c server wasm
	node tests/test_replay_determinism.mjs /tmp/engine_ws_server

test_m8_all: test_m7_all test_m8

.PHONY: test_m10
test_m10: $(BUILD_DIR)/test_m10_realism $(BUILD_DIR)/test_dbw_m10 $(BUILD_DIR)/test_m10_stage2
	$(BUILD_DIR)/test_m10_realism
	$(BUILD_DIR)/test_dbw_m10
	$(BUILD_DIR)/test_m10_stage2

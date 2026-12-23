# MurmurLRS link simulator.
#   make            build the simulator and the four endpoints
#   make baseline   build MurmurLRS endpoints from BASE_REF (default master) for comparison
#   make bench      build both and run the benchmarks (see run_benchmarks.py)
# The encryption key comes from MURMUR_BINDING_PHRASE, default the public CI fixture.

SRC     := ../src
BUILD   := build
GEN     := $(BUILD)/gen
PHRASE  ?= $(if $(MURMUR_BINDING_PHRASE),$(MURMUR_BINDING_PHRASE),ci-only-not-a-secret)

LIBDIRS := $(patsubst %/.,%,$(wildcard $(SRC)/lib/*/.))
INC     := -I$(SRC)/include $(addprefix -I,$(LIBDIRS)) -I$(GEN) -I.
COMMON  := -O2 -g -fPIC -fvisibility=hidden -DTARGET_NATIVE -DUNIT_TEST=1 -DPROGMEM= $(INC)
CXXFLAGS_EP := -std=c++11 $(COMMON)
CFLAGS_EP   := -std=c99 $(COMMON)

STOCK_SRC  := endpoint.cpp $(SRC)/lib/OTA/OTA.cpp $(SRC)/lib/CRC/crc.cpp
MURMUR_CXX := $(SRC)/lib/MurmurLink/MurmurLink.cpp $(SRC)/lib/MurmurSession/MurmurSession.cpp \
              $(wildcard $(SRC)/lib/MurmurSession/vendor/*.cpp)
MURMUR_C   := $(SRC)/lib/MurmurEncrypt/murmur.c $(SRC)/lib/MurmurEncrypt/ascon.c
# endpoint.cpp models tx_main.cpp and rx_main.cpp, so it follows the rules of the tree being built.
RX_MODEL   := $(shell grep -q murmurLinkProven $(SRC)/src/rx_main.cpp 2>/dev/null && echo -DSIM_RX_SYNC_GUARD)
TX_MODEL   := $(shell grep -q tlmSinceRateChange $(SRC)/src/tx_main.cpp 2>/dev/null && echo -DSIM_TX_SYNC_BURST)
TX_MODEL   += $(shell grep -q SyncSpamAmountBeforeChange $(SRC)/src/tx_main.cpp 2>/dev/null && echo -DSIM_TX_LONG_ANNOUNCE)

ENDPOINTS := $(BUILD)/ep_tx_stock.so $(BUILD)/ep_rx_stock.so $(BUILD)/ep_tx_murmur.so $(BUILD)/ep_rx_murmur.so

all: $(BUILD)/linksim $(ENDPOINTS)

$(GEN)/murmur_key_generated.h:
	@mkdir -p $(GEN)
	MURMUR_PHRASE='$(PHRASE)' python3 -I -c "import os,sys; sys.path.insert(0,'$(SRC)/python'); \
from murmur_key import write_key_header; write_key_header('$(GEN)', os.environ['MURMUR_PHRASE'])"

$(GEN)/sim_tables.h: gen_tables.py $(SRC)/src/common.cpp $(SRC)/include/common.h
	@mkdir -p $(GEN)
	python3 -I gen_tables.py $(SRC)/src/common.cpp $@

# Each endpoint links its own copy of the firmware objects and globals.
$(BUILD)/ep_tx_stock.so: $(STOCK_SRC) endpoint_api.h
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS_EP) -DTARGET_TX -DSIM_TX -shared -Wl,-Bsymbolic $(STOCK_SRC) -o $@

$(BUILD)/ep_rx_stock.so: $(STOCK_SRC) endpoint_api.h
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS_EP) -DTARGET_RX -DSIM_RX -shared -Wl,-Bsymbolic $(STOCK_SRC) -o $@

$(BUILD)/murmur_c.o: $(MURMUR_C)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS_EP) -c $(SRC)/lib/MurmurEncrypt/murmur.c -o $(BUILD)/murmur.o
	$(CC) $(CFLAGS_EP) -c $(SRC)/lib/MurmurEncrypt/ascon.c -o $(BUILD)/ascon.o
	ld -r $(BUILD)/murmur.o $(BUILD)/ascon.o -o $@

$(BUILD)/ep_tx_murmur.so: $(STOCK_SRC) $(MURMUR_CXX) $(BUILD)/murmur_c.o $(GEN)/murmur_key_generated.h endpoint_api.h
	$(CXX) $(CXXFLAGS_EP) -DMURMUR_ENCRYPT $(TX_MODEL) -DTARGET_TX -DSIM_TX -shared -Wl,-Bsymbolic \
		$(STOCK_SRC) $(MURMUR_CXX) $(BUILD)/murmur_c.o -o $@

$(BUILD)/ep_rx_murmur.so: $(STOCK_SRC) $(MURMUR_CXX) $(BUILD)/murmur_c.o $(GEN)/murmur_key_generated.h endpoint_api.h
	$(CXX) $(CXXFLAGS_EP) -DMURMUR_ENCRYPT $(RX_MODEL) -DTARGET_RX -DSIM_RX -shared -Wl,-Bsymbolic \
		$(STOCK_SRC) $(MURMUR_CXX) $(BUILD)/murmur_c.o -o $@

$(BUILD)/linksim: linksim.cpp endpoint_api.h $(GEN)/sim_tables.h
	@mkdir -p $(BUILD)
	$(CXX) -std=c++17 -O2 -g -Wall -I$(GEN) -I. linksim.cpp -ldl -o $@

# Endpoints built from another revision (default master) for before/after runs.
BASE_REF ?= master
baseline:
	rm -rf $(BUILD)/baseline-src $(BUILD)/baseline && mkdir -p $(BUILD)/baseline-src
	git -C .. archive $(BASE_REF) src | tar -x -C $(BUILD)/baseline-src
	$(MAKE) SRC=$(BUILD)/baseline-src/src BUILD=$(BUILD)/baseline \
		$(BUILD)/baseline/ep_tx_murmur.so $(BUILD)/baseline/ep_rx_murmur.so

bench: all baseline
	python3 -I run_benchmarks.py

clean:
	rm -rf $(BUILD)

.PHONY: all baseline bench clean

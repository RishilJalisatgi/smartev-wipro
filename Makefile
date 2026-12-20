# SmartEV - build with GCC on Linux / WSL.
#   make            build build/smartev (Person A + Person B + telemetry)
#   make stub       Person A standalone with the log-only Person B stub
#   make test       all unit, integration and end-to-end tests
#   make scenarios  run the three scenarios into output/
#   make dashboard  start the browser dashboard on http://127.0.0.1:5050/
CC      ?= gcc
CFLAGS  ?= -Wall -Wextra -std=c11 -O2 -g
CFLAGS  += -Iinclude
LDLIBS  := -lm

A_SRC := $(wildcard src/*.c)
B_SRC := $(wildcard src/personb/*.c)
HDRS  := $(wildcard include/*.h src/personb/*.h)
BIN   := build/smartev

.PHONY: all stub test scenarios dashboard clean

all: $(BIN)

$(BIN): $(A_SRC) $(B_SRC) $(HDRS) | build
	$(CC) $(CFLAGS) -o $@ $(A_SRC) $(B_SRC) $(LDLIBS)

stub: $(A_SRC) integration/stub/personb_stub.c | build
	$(CC) $(CFLAGS) -o build/smartev_stub $(A_SRC) integration/stub/personb_stub.c $(LDLIBS)

build:
	mkdir -p build

test:
	bash tests/run_tests.sh

scenarios: $(BIN)
	bash run_scenarios.sh

dashboard: $(BIN)
	sh dashboard/run_dashboard.sh

clean:
	rm -rf build output logs/*.log gps.csv dtc_report.txt

# Host build of the gesture library + CSV replay tool (no ESP-IDF needed).
LIB    := ../../lib/gesture_detect
CC     ?= cc
CFLAGS ?= -std=c99 -O2 -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wfloat-conversion -Werror
SRC    := gesture_replay.c $(wildcard $(LIB)/*.c)

gesture_replay: $(SRC) $(wildcard $(LIB)/*.h)
	$(CC) $(CFLAGS) -I$(LIB) -o $@ $(SRC) -lm

clean:
	rm -f gesture_replay
.PHONY: clean

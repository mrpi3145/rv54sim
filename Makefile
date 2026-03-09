CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra -std=c11

all: rv64emu

rv64emu: emulator.c
	$(CC) $(CFLAGS) -o $@ emulator.c

clean:
	rm -f rv64emu

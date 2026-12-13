CC      := gcc
CFLAGS  := -std=c99 -Wall -Wextra -Werror -Iinclude
LDFLAGS := -lm

.PHONY: all test example clean

all: test example

test: src/altiguard.c tests/test_altiguard.c
	$(CC) $(CFLAGS) src/altiguard.c tests/test_altiguard.c -o test_altiguard $(LDFLAGS)
	./test_altiguard

example: src/altiguard.c examples/flight_sim.c
	$(CC) $(CFLAGS) src/altiguard.c examples/flight_sim.c -o flight_sim $(LDFLAGS)
	./flight_sim

clean:
	rm -f test_altiguard flight_sim

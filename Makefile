CC      ?= gcc
CFLAGS  ?= -std=c99 -Wall -Wextra -Werror -O2 -Iinclude
SAN     := -fsanitize=address,undefined -fno-sanitize-recover=all

all: test example

test: tests/test_pid.c src/pid.c include/pid.h
	$(CC) $(CFLAGS) $(SAN) tests/test_pid.c src/pid.c -lm -o /tmp/pid_test
	/tmp/pid_test

example: examples/thermal_loop.c src/pid.c include/pid.h
	$(CC) $(CFLAGS) examples/thermal_loop.c src/pid.c -lm -o /tmp/pid_example
	/tmp/pid_example

clean:
	rm -f /tmp/pid_test /tmp/pid_example

.PHONY: all test example clean

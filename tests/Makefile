# Logic tests that run on a computer: make (or `make test` from the project root)
CFLAGS := -std=gnu11 -O1 -w -Istubs -I../Core/Inc

all: test_heater test_motion
	./test_heater
	./test_motion

test_heater: test_heater.c ../Core/Src/heater.c
	$(CC) $(CFLAGS) $^ -lm -o $@

test_motion: test_motion.c ../Core/Src/motion.c ../Core/Src/homing.c
	$(CC) $(CFLAGS) $^ -lm -o $@

clean:
	rm -f test_heater test_motion

.PHONY: all clean

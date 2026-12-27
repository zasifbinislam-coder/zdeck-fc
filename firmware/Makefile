CFLAGS=-Wall -Wextra -O2
CORE=$(wildcard core/*.c) $(wildcard drivers/*.c) $(wildcard link/*.c) $(wildcard log/*.c) ../sim/fc_sim.c
TESTS=$(patsubst %.c,%,$(wildcard tests/*.c))

test: $(TESTS)
	@fail=""; for t in $(TESTS); do echo "== $$t"; ./$$t || fail="$$fail $$t"; done; \
	if [ -n "$$fail" ]; then echo "FAILED:$$fail"; exit 1; fi

tests/%: tests/%.c $(CORE) $(wildcard core/*.h link/*.h log/*.h tests/data/*.h drivers/*.h ../sim/*.h tests/*.h)
	cc $(CFLAGS) -o $@ $(filter %.c,$^) -lm

clean:
	rm -f $(TESTS)

# software-in-the-loop over UDP MAVLink (host only)
sitl: ../sim/sitl.c $(CORE) $(wildcard core/*.h link/*.h log/*.h drivers/*.h ../sim/*.h tests/*.h)
	cc $(CFLAGS) -o $@ $(filter %.c,$^) -lm

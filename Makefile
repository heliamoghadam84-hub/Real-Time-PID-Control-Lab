CFLAGS = -std=c11 -O2 -Wall -Wextra -Wpedantic
sim: main.c control.c control.h
	$(CC) $(CFLAGS) main.c control.c -lm -o sim
.PHONY: test
test: sim
	$(CC) $(CFLAGS) test.c control.c -lm -o tests
	./tests
	./sim
	test "$$(wc -l < trace.csv)" -eq 6001
	! ./sim nan 0 0

study: study.c control.c control.h
	$(CC) $(CFLAGS) study.c control.c -lm -o study

.PHONY: report
report: sim study
	./sim
	./study > comparison.csv
	python3 validate.py

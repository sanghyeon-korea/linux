CC = gcc
CFLAGS = -O2 -Wall

proj: proj.c
	$(CC) $(CFLAGS) -o proj proj.c -lwiringPi -lm -lpthread

clean:
	rm -f proj

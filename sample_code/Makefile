# Simple Makefile for filter, PID, and scheduler sample code

CC = gcc
CFLAGS = -Wall -Wextra -O2 -std=c11
LDFLAGS = -lm

TARGET = demo
SRCS = main.c filter.c pid.c scheduler.c mixer.c
OBJS = $(SRCS:.c=.o)

.PHONY: all clean run

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $(TARGET) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

run: $(TARGET)
	./$(TARGET)

# Dependencies
main.o: main.c platform.h maths.h filter.h pid.h scheduler.h mixer.h
filter.o: filter.c platform.h maths.h filter.h
pid.o: pid.c platform.h maths.h filter.h pid.h
scheduler.o: scheduler.c platform.h scheduler.h
mixer.o: mixer.c platform.h maths.h mixer.h

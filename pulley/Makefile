# pulley/Makefile
CC      := gcc
CFLAGS  := -O2 -Wall -Wextra -Wpedantic -std=c11
LDFLAGS := -lgpiod -lm

SRCS    := pulley_ctrl.c motor.c amt102.c quad_decode.c
OBJS    := $(SRCS:.c=.o)
TARGET  := pulley_ctrl

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

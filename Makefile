CC ?= gcc
CFLAGS := -std=c11 -Wall -Wextra -Werror -g -O0 $(shell pkg-config --cflags libgpiod)
LDFLAGS := $(shell pkg-config --libs libgpiod) -lrt

TARGET := blink_pin32
SRCS := main.c
OBJS := $(SRCS:.c=.o)

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

clean:
	rm -f $(OBJS) $(TARGET)
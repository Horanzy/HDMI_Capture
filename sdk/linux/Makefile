CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=c11
LDFLAGS ?= -L/usr/local/lib -Wl,-rpath,/usr/local/lib
LIBS    ?= -lftd3xx -lpthread -lm

TARGET  := hdmi_capture_rx
SRCS    := hdmi_capture_rx.c

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS) $(LIBS)

clean:
	rm -f $(TARGET) *.ppm

.PHONY: all clean

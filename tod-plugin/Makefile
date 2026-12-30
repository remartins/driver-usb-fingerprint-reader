CC ?= gcc
PKG_CONFIG ?= pkg-config

CFLAGS := -O2 -fPIC -Wall -Wextra -Wno-unused-parameter \
          -I../crates/cs9711-core/include \
          $(shell $(PKG_CONFIG) --cflags libfprint-2-tod-1 glib-2.0 gusb gmodule-2.0)

LDFLAGS := -shared ../target/release/libcs9711_core.a \
           $(shell $(PKG_CONFIG) --libs libfprint-2-tod-1 glib-2.0 gusb gmodule-2.0) \
           -lpthread -ldl -lm

TARGET := libfprint-2-tod-cs9711.so

.PHONY: all clean

all: $(TARGET)

$(TARGET): cs9711_tod.c ../target/release/libcs9711_core.a ../crates/cs9711-core/include/cs9711_core.h
	$(CC) $(CFLAGS) -o $@ cs9711_tod.c $(LDFLAGS)

clean:
	rm -f $(TARGET)

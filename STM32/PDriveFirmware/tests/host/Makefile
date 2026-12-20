# Tests PC de PDriveFirmware (aucune carte nécessaire).
#
#   make                 # compile et lance (gcc par défaut)
#   make CC="zig cc"     # avec zig (pip install ziglang : python -m ziglang cc)
#   make clean

CC      ?= gcc
CFLAGS  ?= -std=c11 -Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion -g -O1
LDFLAGS ?= -lm

APP     := ../../App
HARNESS := ../../../tests/host

INCLUDES := -I$(APP)/protocol -I$(APP)/config -I$(HARNESS)

SRCS := \
	test_main.c \
	test_pd_proto.c \
	test_pd_params.c \
	$(APP)/config/pd_params.c \
	$(APP)/protocol/pd_proto.c \
	$(APP)/protocol/pd_link.c

TARGET := run_host_tests.exe

.PHONY: all test clean

all: test

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(INCLUDES) $(SRCS) -o $@ $(LDFLAGS)

test: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET) *.o *.pdb *.ilk

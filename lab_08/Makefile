# Target executable name
TARGET = robotest

# Compiler and optimization flags
CC = gcc

GTK4_CFLAGS = $(shell pkg-config --cflags gtk4)
GTK4_LIBS = $(shell pkg-config --libs gtk4)

VOSK_DIR ?= /home/user-4700/dev/vosk-linux-aarch64-0.3.45

CFLAGS = -Wall -Wextra -O3 $(GTK4_CFLAGS) -I$(VOSK_DIR)
LIBS = -lgpiod -lpthread -lm $(GTK4_LIBS) -L$(VOSK_DIR) -Wl,-rpath,$(VOSK_DIR) -lvosk -lasound

# Automatically find all .c files in the current directory
SRCS = $(wildcard *.c)
OBJS = $(SRCS:.c=.o)

# Default rule to build the application
all: $(TARGET)

# Link object files into the final executable
$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $^ -o $@ $(LIBS)

# Compile .c files to .o files
%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# Clean up build artifacts
clean:
	rm -f *.o $(TARGET)

.PHONY: all clean

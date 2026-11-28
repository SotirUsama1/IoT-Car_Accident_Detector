CXX = g++
CXXFLAGS = -Wall -Wextra -std=c++20 -O2
LDFLAGS = -li2c -lcurl -pthread

SRCS = MCAL/i2c.cpp \
       MCAL/uart.cpp \
       HAL/mpu9265.cpp \
       HAL/gps_neo6m.cpp \
       Services/thingsboard.cpp \
       APP/accident_detector.cpp \
       APP/main.cpp

OBJS = $(SRCS:.cpp=.o)
TARGET = accident_system

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(OBJS) -o $(TARGET) $(LDFLAGS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean

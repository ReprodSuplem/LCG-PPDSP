CXX      := g++
CXXFLAGS := -O3 -std=c++17 -Wall -Wextra

all: qiu_lc

qiu_lc: qiu_lc_ppdsp.cpp
	$(CXX) $(CXXFLAGS) -o $@ $<

clean:
	rm -f qiu_lc

.PHONY: all clean

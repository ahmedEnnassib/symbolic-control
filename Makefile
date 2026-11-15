# Recipe lines must begin with a tab.
.DEFAULT_GOAL := all
.DELETE_ON_ERROR:

CXX := g++
AR := ar

CPPFLAGS ?=
CXXFLAGS ?= -O2 -g -Wall -Wextra -Wpedantic
LDFLAGS ?=
LDLIBS ?=

OBJ_DIR := build/obj
BIN_DIR := build/bin
LIB_DIR := build/lib
LIBRARY := $(LIB_DIR)/libsymbolic.a

# Recursively discover sources.
rwildcard = $(wildcard $(1)$(2)) $(foreach d,$(wildcard $(1)*/),$(call rwildcard,$(d),$(2)))

LIB_SOURCES := $(call rwildcard,src/,*.cpp)
LIB_OBJECTS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(LIB_SOURCES))

# Each application has apps/<name>/main.cpp.
APPS := $(patsubst apps/%/main.cpp,%,$(wildcard apps/*/main.cpp))
EXECUTABLES := $(addprefix $(BIN_DIR)/,$(APPS))
APP_OBJECTS :=

CHECK_SOURCES := $(call rwildcard,tests/,*_check.cpp)
CHECK_OBJECTS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(CHECK_SOURCES))
CHECK_EXECUTABLES := $(patsubst tests/%.cpp,$(BIN_DIR)/checks/%,$(CHECK_SOURCES))

.PHONY: all library apps check clean

all: library apps

library: $(LIBRARY)

apps: $(EXECUTABLES)

check: $(CHECK_EXECUTABLES)
	@test -n "$^" || { printf '%s\n' 'No check programs found' >&2; exit 1; }
	@set -e; for check in $^; do \
		printf 'Running %s\n' "$$check"; \
		"$$check"; \
	done

$(LIBRARY): $(LIB_OBJECTS)
	mkdir -p $(@D)
	rm -f $@
	$(AR) rcs $@ $^

$(OBJ_DIR)/%.o: %.cpp Makefile
	mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) -Iinclude $(CXXFLAGS) -std=c++20 -MMD -MP -c $< -o $@

# Include each application's helper sources.
define APP_RULE
APP_OBJECTS += $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(call rwildcard,apps/$(1)/,*.cpp))
$(BIN_DIR)/$(1): $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(call rwildcard,apps/$(1)/,*.cpp)) $(LIBRARY)
	mkdir -p $$(@D)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $$^ $(LDLIBS) -o $$@
endef

$(foreach app,$(APPS),$(eval $(call APP_RULE,$(app))))

$(CHECK_EXECUTABLES): $(BIN_DIR)/checks/%: $(OBJ_DIR)/tests/%.o $(LIBRARY)
	mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

-include $(LIB_OBJECTS:.o=.d) $(APP_OBJECTS:.o=.d) $(CHECK_OBJECTS:.o=.d)

clean:
	rm -rf build
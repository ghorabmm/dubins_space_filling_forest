TARGET := main
OBJDIR := obj
DBGDIR := debug
RELDIR := release

CPLEX_ROOT_DIR := /opt/ibm/ILOG/CPLEX_Studio_Community201/cplex

SOURCES := $(wildcard src/*.cpp)
SOURCES := $(SOURCES:src/%=%)
OBJECTS := $(patsubst %.c,%.o, $(patsubst %.cpp,%.o,$(SOURCES)))

RAPID_DIR := lib/rapid-2.01
GDIP_DIR := lib/gdip/gdip
TRAJECTORIES_DIR := lib/RapidQuadrocopterTrajectories
RAPID_LIB := $(RAPID_DIR)/libRAPID.a
GDIP_LIB := $(GDIP_DIR)/lib/libopendubins_core.a
TRAJECTORIES_LIB := $(TRAJECTORIES_DIR)/lib/libquad-trajectories.a
LOCAL_LIBS := $(RAPID_LIB) $(GDIP_LIB) $(TRAJECTORIES_LIB)

# FLANN and YAML-CPP use the system development packages, not their submodules.
INCLUDE := -I. -I$(RAPID_DIR) -I$(GDIP_DIR)/include -I$(TRAJECTORIES_DIR)/C++
LIBPATH := -L$(RAPID_DIR) -L$(GDIP_DIR)/lib -L$(TRAJECTORIES_DIR)/lib
LIBS := -lgmp -lRAPID -llz4 -lyaml-cpp -lopendubins_core -lquad-trajectories

CXXFLAGS ?= -std=c++17
CXX ?= g++

DBGEXE := $(DBGDIR)/$(TARGET)
DBGOBJS := $(addprefix $(OBJDIR)/, $(addprefix $(DBGDIR)/, $(OBJECTS)))
DBGFLAGS := $(CXXFLAGS) -g -O0

RELEXE := $(RELDIR)/$(TARGET)
RELOBJS := $(addprefix $(OBJDIR)/, $(addprefix $(RELDIR)/, $(OBJECTS)))
RELFLAGS := $(CXXFLAGS) -O3 -fno-math-errno

.PHONY: all clean debug release prep rapid install gdip concorde lkh solver trajectories

all: release

############ DEBUG ###############
debug: $(DBGEXE)

$(DBGEXE): $(DBGOBJS) $(LOCAL_LIBS)
	$(CXX) $(DBGFLAGS) $(LDFLAGS) -o $@ $(DBGOBJS) $(LIBPATH) $(LIBS)

$(OBJDIR)/$(DBGDIR)/%.o: src/%.cpp | prep $(LOCAL_LIBS)
	$(CXX) $(CPPFLAGS) $(DBGFLAGS) $(INCLUDE) -MMD -MP -c $< -o $@

############ RELEASE ###############
release: $(RELEXE)

$(RELEXE): $(RELOBJS) $(LOCAL_LIBS)
	$(CXX) $(RELFLAGS) $(LDFLAGS) -o $@ $(RELOBJS) $(LIBPATH) $(LIBS)

$(OBJDIR)/$(RELDIR)/%.o: src/%.cpp | prep $(LOCAL_LIBS)
	$(CXX) $(CPPFLAGS) $(RELFLAGS) $(INCLUDE) -MMD -MP -c $< -o $@

############# COMMON ##############
prep:
	@mkdir -p $(OBJDIR)/$(DBGDIR) $(OBJDIR)/$(RELDIR) $(DBGDIR) $(RELDIR)

# All dependencies, including installed GDIP headers, precede compilation.
# This target only installs into the checkout and does not require sudo.
install: release

solver: concorde lkh

rapid: $(RAPID_LIB)

$(RAPID_LIB): $(wildcard $(RAPID_DIR)/*.C $(RAPID_DIR)/*.H)
	@test -f $(RAPID_DIR)/RAPID.C || { echo "Place the RAPID 2.01 sources in $(RAPID_DIR); see README.md."; exit 1; }
	cd $(RAPID_DIR) && $(CXX) -std=c++98 -O2 -c RAPID.C build.C collide.C overlap.C
	cd $(RAPID_DIR) && $(AR) rcs libRAPID.a RAPID.o build.o collide.o overlap.o

gdip: $(GDIP_LIB)

$(GDIP_LIB): $(wildcard $(GDIP_DIR)/core/CMakeLists.txt $(GDIP_DIR)/core/src/opendubins/*.cpp $(GDIP_DIR)/core/src/opendubins/*.h)
	@test -f $(GDIP_DIR)/core/CMakeLists.txt || { echo "Initialize lib/gdip with git submodule update --init --recursive; see README.md."; exit 1; }
	cmake -S $(GDIP_DIR)/core -B $(GDIP_DIR)/build-core -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER="$(CXX)" -DCMAKE_INSTALL_PREFIX="$(abspath $(GDIP_DIR))"
	+cmake --build $(GDIP_DIR)/build-core
	cmake --install $(GDIP_DIR)/build-core

concorde:
	@echo "Preparing Concorde solver..."
	@cd ./solver/concorde; ./install.sh $(CPLEX_ROOT_DIR)

lkh:
	@echo "Preparing LKH solver..."
	@cd ./solver/lkh; ./install.sh

trajectories: $(TRAJECTORIES_LIB)

$(TRAJECTORIES_LIB): $(wildcard $(TRAJECTORIES_DIR)/makefile $(TRAJECTORIES_DIR)/C++/*.cpp $(TRAJECTORIES_DIR)/C++/*.h)
	@test -f $(TRAJECTORIES_DIR)/makefile || { echo "Initialize lib/RapidQuadrocopterTrajectories with git submodule update --init --recursive; see README.md."; exit 1; }
	@mkdir -p $(TRAJECTORIES_DIR)/obj/lib $(TRAJECTORIES_DIR)/lib
	+$(MAKE) -C $(TRAJECTORIES_DIR) CXX="$(CXX)"

clean:
	@echo "Cleaning..."
	@rm -rf $(OBJDIR)
	@rm -rf $(RELDIR)
	@rm -rf $(DBGDIR)

-include $(DBGOBJS:.o=.d) $(RELOBJS:.o=.d)

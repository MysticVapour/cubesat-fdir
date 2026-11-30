#include <Flight/Top/FlightTopologyAc.hpp>
#include <Fw/Types/MallocAllocator.hpp>

namespace Flight {

Fw::MallocAllocator mallocator;

// 10 Hz base tick from SimHub; divisors give 10 Hz, 1 Hz, 0.1 Hz
Svc::RateGroupDriver::DividerSet rateGroupDivisorsSet{{{1, 0}, {10, 0}, {100, 0}}};
Svc::ActiveRateGroup::ContextArray rg10HzContext(0);
Svc::ActiveRateGroup::ContextArray rg1HzContext(0);
Svc::ActiveRateGroup::ContextArray rg0_1HzContext(0);

static void configureTopology() {
    rateGroupDriver.configure(rateGroupDivisorsSet);
    rg10Hz.configure(rg10HzContext);
    rg1Hz.configure(rg1HzContext);
    rg0_1Hz.configure(rg0_1HzContext);
    cmdSeq.allocateBuffer(0, mallocator, 16 * 1024);
    FileHandling::prmDb.configure("PrmDb.dat");
}

void setupTopology(const TopologyState& state) {
    initComponents(state);
    setBaseIds();
    connectComponents();
    regCommands();
    configComponents(state);
    configureTopology();
    readParameters();
    loadParameters();
    // With the cooperative OSAL, "starting" a task only registers it with the scheduler
    startTasks(state);
}

U64 runLockstep(const TopologyState& state) {
    if (!simHub.connectSim(state.socketPath)) {
        return 0;
    }
    return simHub.runLoop();
}

void teardownTopology(const TopologyState& state) {
    stopTasks(state);
    freeThreads(state);
    cmdSeq.deallocateBuffer(mallocator);
    tearDownComponents(state);
    deinitComponents(state);
}

}  // namespace Flight

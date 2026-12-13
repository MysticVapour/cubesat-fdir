#include <Flight/Top/FlightTopologyAc.hpp>
#include <Fw/Types/MallocAllocator.hpp>

namespace Flight {

Fw::MallocAllocator mallocator;

// 10 Hz base tick from SimHub; divisors give 10 Hz, 1 Hz, 0.1 Hz
Svc::RateGroupDriver::DividerSet rateGroupDivisorsSet{{{1, 0}, {10, 0}, {100, 0}}};
Svc::ActiveRateGroup::ContextArray rg10HzContext(0);
Svc::ActiveRateGroup::ContextArray rg1HzContext(0);
Svc::ActiveRateGroup::ContextArray rg0_1HzContext(0);

// Baseline limit table: classical red limits -> stored safe-mode sequence.
// mode mask bits: 0 BOOT, 1 DETUMBLE, 2 SAFE, 3 NOMINAL, 4 DOWNLINK
static void configureLimits() {
    using L = Components::LimitMonitor;
    const U8 ALL = 0x1F, OPS = (1 << 3) | (1 << 4), CL = (1 << 2) | (1 << 3) | (1 << 4);
    const FwChanIdType epsB = eps.getIdBase(), adcsB = adcs.getIdBase();
    // power
    limitMon.addEntry(epsB + Components::Eps::CH_BATTVOLTAGE, L::T_F32, 6.8f, 8.45f, 5, ALL, L::A_SAFE);
    limitMon.addEntry(epsB + Components::Eps::CH_SOCESTIMATE, L::T_F32, 0.30f, 1.01f, 5, ALL, L::A_SAFE);
    // thermal
    limitMon.addEntry(epsB + Components::Eps::CH_BATTTEMP, L::T_F32, -5.0f, 45.0f, 10, ALL, L::A_SAFE);
    limitMon.addEntry(epsB + Components::Eps::CH_OBCTEMP, L::T_F32, -30.0f, 70.0f, 10, ALL, L::A_SAFE);
    // attitude / actuators
    limitMon.addEntry(adcsB + Components::Adcs::CH_RATENORMDEG, L::T_F32, -1.0f, 2.0f, 10, CL, L::A_SAFE);
    limitMon.addEntry(adcsB + Components::Adcs::CH_WHEELRPMMAX, L::T_F32, -1.0f, 5800.0f, 3, CL, L::A_SAFE);
    limitMon.addEntry(adcsB + Components::Adcs::CH_POINTERRDEG, L::T_F32, -1.0f, 10.0f, 600, OPS, L::A_SAFE);
    limitMon.addEntry(adcsB + Components::Adcs::CH_WHEELFAILMASK, L::T_U8, -0.5f, 0.5f, 2, CL, L::A_SAFE);
    // information only (yellow): star tracker outage, gyro validity
    limitMon.addEntry(adcsB + Components::Adcs::CH_STAGES, L::T_F32, -1.0f, 600.0f, 1, OPS, L::A_EVENT);
    limitMon.addEntry(adcsB + Components::Adcs::CH_GYROVALID, L::T_BOOL, 0.5f, 1.5f, 3, CL, L::A_SAFE);
}

static void configureTopology() {
    rateGroupDriver.configure(rateGroupDivisorsSet);
    rg10Hz.configure(rg10HzContext);
    rg1Hz.configure(rg1HzContext);
    rg0_1Hz.configure(rg0_1HzContext);
    cmdSeq.allocateBuffer(0, mallocator, 16 * 1024);
    FileHandling::prmDb.configure("PrmDb.dat");
    configureLimits();
    // memory regions exposed to SEU injection (region id -> block); see faults/injector.py
    Components::SimHub::registerSeuRegion(0, "adcs.gains", &adcs.gains(), sizeof(Components::Adcs::Gains));
    Components::SimHub::registerSeuRegion(1, "eps.config", &eps.config(), sizeof(Components::Eps::Config));
    Components::SimHub::registerSeuRegion(2, "limitMon.table", limitMon.table(),
                                          sizeof(Components::LimitMonitor::Entry) * Components::LimitMonitor::MAX_ENTRIES);
}

void setupTopology(const TopologyState& state) {
    initComponents(state);
    setBaseIds();
    connectComponents();
    regCommands();
    configComponents(state);
    configureTopology();
    fdir.configure(state.fdirEnabled);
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

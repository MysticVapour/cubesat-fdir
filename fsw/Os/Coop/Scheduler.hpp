// Deterministic cooperative scheduler for thread-virtualised F Prime.
//
// Every Os::Task (one per active component) and every Os::Queue registers here.
// runUntilIdle() sweeps the tasks round-robin in registration order, invoking one
// slice (one message dispatch) each, until every registered queue is empty.
// Registration order is fixed by the autocoded topology, so execution order --
// and therefore every output byte -- is a pure function of the inputs.
#ifndef OS_COOP_SCHEDULER_HPP
#define OS_COOP_SCHEDULER_HPP
#include "Os/Queue.hpp"
#include "Os/Task.hpp"
namespace Os {
namespace Coop {
class Scheduler : public Os::TaskRegistry, public Os::QueueRegistry {
  public:
    static constexpr FwSizeType MAX_TASKS = 64;
    static constexpr FwSizeType MAX_QUEUES = 128;
    struct Stats {
        U32 rounds = 0;
        U32 slices = 0;
        U32 pending_after = 0;
    };
    static Scheduler& instance();
    // Must be called before any component init()/start()
    void install();
    void addTask(Os::Task* task) override;
    void removeTask(Os::Task* task) override;
    void registerQueue(Os::Queue* queue) override;
    FwSizeType pendingMessages();
    Stats runUntilIdle(U32 max_rounds);
    FwSizeType numTasks() const { return m_nTasks; }
    const char* taskName(FwSizeType i);
    // CPU time (ns, CLOCK_THREAD_CPUTIME_ID) consumed by task i since last reset
    U64 taskCpuNs(FwSizeType i) const { return m_cpuNs[i]; }
    void resetCpu();
  private:
    Os::Task* m_tasks[MAX_TASKS] = {};
    Os::TaskString m_names[MAX_TASKS];
    U64 m_cpuNs[MAX_TASKS] = {};
    FwSizeType m_nTasks = 0;
    Os::Queue* m_queues[MAX_QUEUES] = {};
    FwSizeType m_nQueues = 0;
    // queue owned by each task (matched by object name); queues of *queued* components
    // are drained by their own scheduled ports, so they do not count towards idleness
    Os::Queue* m_taskQueue[MAX_TASKS] = {};
    FwSizeType m_mappedTasks = 0;
    void mapQueues();
};
}  // namespace Coop
}  // namespace Os
#endif

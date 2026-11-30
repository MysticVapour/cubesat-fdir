#include "Os/Coop/Scheduler.hpp"
#include <time.h>
#include "Fw/Types/Assert.hpp"
namespace Os {
namespace Coop {
static U64 thread_cpu_ns() {
    timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<U64>(ts.tv_sec) * 1000000000ULL + static_cast<U64>(ts.tv_nsec);
}
Scheduler& Scheduler::instance() {
    // Intentionally immortal: component (and thus Os::Task) destructors run during static
    // destruction and call removeTask(); the registry must outlive them.
    static Scheduler* s = new Scheduler();
    return *s;
}
void Scheduler::install() {
    Os::Task::registerTaskRegistry(this);
    Os::Queue::setRegistry(this);
}
void Scheduler::addTask(Os::Task* task) {
    FW_ASSERT(m_nTasks < MAX_TASKS, static_cast<FwAssertArgType>(m_nTasks));
    m_names[m_nTasks] = task->getName();
    m_tasks[m_nTasks++] = task;
}
void Scheduler::removeTask(Os::Task* task) {
    for (FwSizeType i = 0; i < m_nTasks; i++) {
        if (m_tasks[i] == task) {
            m_tasks[i] = nullptr;
        }
    }
}
void Scheduler::registerQueue(Os::Queue* queue) {
    FW_ASSERT(m_nQueues < MAX_QUEUES, static_cast<FwAssertArgType>(m_nQueues));
    m_queues[m_nQueues++] = queue;
}
void Scheduler::mapQueues() {
    for (FwSizeType i = 0; i < m_nTasks; i++) {
        m_taskQueue[i] = nullptr;
        for (FwSizeType q = 0; q < m_nQueues; q++) {
            if (m_queues[q]->getName() == m_names[i]) {
                m_taskQueue[i] = m_queues[q];
                break;
            }
        }
    }
    m_mappedTasks = m_nTasks;
}
FwSizeType Scheduler::pendingMessages() {
    if (m_mappedTasks != m_nTasks) {
        mapQueues();
    }
    FwSizeType n = 0;
    for (FwSizeType i = 0; i < m_nTasks; i++) {
        if (m_tasks[i] != nullptr && m_taskQueue[i] != nullptr) {
            n += m_taskQueue[i]->getMessagesAvailable();
        }
    }
    return n;
}
const char* Scheduler::taskName(FwSizeType i) { return m_names[i].toChar(); }
void Scheduler::resetCpu() {
    for (FwSizeType i = 0; i < m_nTasks; i++) {
        m_cpuNs[i] = 0;
    }
}
Scheduler::Stats Scheduler::runUntilIdle(U32 max_rounds) {
    Stats st;
    // Always run at least one full sweep so that freshly started tasks pass their
    // CREATED -> DISPATCHING preamble stage.
    do {
        for (FwSizeType i = 0; i < m_nTasks; i++) {
            if (m_tasks[i] == nullptr) {
                continue;
            }
            const U64 t0 = thread_cpu_ns();
            m_tasks[i]->invokeRoutine();
            m_cpuNs[i] += thread_cpu_ns() - t0;
            st.slices++;
        }
        st.rounds++;
    } while (pendingMessages() > 0 && st.rounds < max_rounds);
    st.pending_after = static_cast<U32>(pendingMessages());
    return st;
}
}  // namespace Coop
}  // namespace Os

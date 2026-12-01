// SimHub implementation. Wire protocol: see src/fdirsim/bridge/protocol.py.
#include "Components/SimHub/SimHub.hpp"
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstring>
#include "Fw/Types/Assert.hpp"
#include "Os/Coop/RawTime.hpp"
#include "Os/Coop/Scheduler.hpp"

namespace Components {

namespace {
enum MsgType : U8 { MSG_HELLO = 0, MSG_TICK = 1, MSG_DONE = 2, MSG_SHUTDOWN = 3 };
enum SpecialDev : U8 {
    DEV_RADIO_RX = 8,
    DEV_RADIO_STATUS = 9,
    DEV_SEU = 11,
    DEV_RADIO_TX = 35,
    DEV_WDOG = 36,
    DEV_SCHED = 0xF0,
    DEV_EGSE = 0xF1,
};
constexpr U32 MAX_ROUNDS = 100000;
constexpr U16 DEV_MAX = 64;  // == Sim.DEV_FRAME_MAX (Ports.fpp)

struct SeuEntry {
    const char* name = nullptr;
    U8* base = nullptr;
    FwSizeType len = 0;
};
SeuEntry g_seu[64];

template <typename T>
void put(std::vector<U8>& v, T x) {
    U8 b[sizeof(T)];
    std::memcpy(b, &x, sizeof(T));  // little-endian host (x86_64/aarch64)
    v.insert(v.end(), b, b + sizeof(T));
}
template <typename T>
T get(const U8* p) {
    T x;
    std::memcpy(&x, p, sizeof(T));
    return x;
}
}  // namespace

void SimHub::registerSeuRegion(U16 id, const char* name, void* base, FwSizeType len) {
    FW_ASSERT(id < 64, id);
    g_seu[id].name = name;
    g_seu[id].base = static_cast<U8*>(base);
    g_seu[id].len = len;
}

SimHub::SimHub(const char* const compName)
    : SimHubComponentBase(compName),
      m_sock(-1),
      m_tick(0),
      m_obcNs(0),
      m_primed(false),
      m_radioFree(0),
      m_txThisTick(0),
      m_statusPending(false),
      m_framesTx(0),
      m_bytesRx(0),
      m_wdogStrokes(0) {
    for (U32 i = 0; i < 256; i++) {
        m_dev[i] = Sim::DevFrame();
        m_out[i] = Sim::DevFrame();
        m_outValid[i] = false;
    }
}

SimHub::~SimHub() {
    if (m_sock >= 0) {
        ::close(m_sock);
    }
}

bool SimHub::connectSim(const char* socketPath) {
    m_sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (m_sock < 0) {
        return false;
    }
    sockaddr_un addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, socketPath, sizeof(addr.sun_path) - 1);
    if (::connect(m_sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        return false;
    }
    // HELLO: version + task names (for CPU accounting on the host side)
    std::vector<U8> m;
    m.push_back(MSG_HELLO);
    put<U32>(m, PROTOCOL_VERSION);
    Os::Coop::Scheduler& s = Os::Coop::Scheduler::instance();
    put<U16>(m, static_cast<U16>(s.numTasks()));
    for (FwSizeType i = 0; i < s.numTasks(); i++) {
        const char* n = s.taskName(i);
        const U8 l = static_cast<U8>(std::strlen(n));
        m.push_back(l);
        m.insert(m.end(), n, n + l);
    }
    return sendMsg(m);
}

bool SimHub::recvMsg(std::vector<U8>& out) {
    U32 len = 0;
    U8* p = reinterpret_cast<U8*>(&len);
    FwSizeType got = 0;
    while (got < 4) {
        ssize_t r = ::recv(m_sock, p + got, 4 - got, 0);
        if (r <= 0) {
            return false;
        }
        got += static_cast<FwSizeType>(r);
    }
    out.resize(len);
    got = 0;
    while (got < len) {
        ssize_t r = ::recv(m_sock, out.data() + got, len - got, 0);
        if (r <= 0) {
            return false;
        }
        got += static_cast<FwSizeType>(r);
    }
    return true;
}

bool SimHub::sendMsg(const std::vector<U8>& msg) {
    U32 len = static_cast<U32>(msg.size());
    std::vector<U8> buf;
    buf.reserve(len + 4);
    put<U32>(buf, len);
    buf.insert(buf.end(), msg.begin(), msg.end());
    FwSizeType sent = 0;
    while (sent < buf.size()) {
        ssize_t r = ::send(m_sock, buf.data() + sent, buf.size() - sent, 0);
        if (r <= 0) {
            return false;
        }
        sent += static_cast<FwSizeType>(r);
    }
    return true;
}

U64 SimHub::runLoop() {
    std::vector<U8> msg;
    while (recvMsg(msg)) {
        if (msg.empty()) {
            continue;
        }
        if (msg[0] == MSG_SHUTDOWN) {
            break;
        }
        if (msg[0] == MSG_TICK) {
            if (!handleTick(msg.data() + 1, msg.size() - 1)) {
                break;
            }
        }
    }
    return m_tick;
}

bool SimHub::handleTick(const U8* b, FwSizeType len) {
    FW_ASSERT(len >= 18, static_cast<FwAssertArgType>(len));
    m_tick = get<U64>(b);
    m_obcNs = get<U64>(b + 8);
    const U16 nItems = get<U16>(b + 16);
    Os::Coop::RawTime::CoopRawTime::setSimNs(m_obcNs);

    // age all held device frames, then apply this tick's arrivals
    for (U32 i = 0; i < 256; i++) {
        if (m_dev[i].get_valid()) {
            m_dev[i].set_age(m_dev[i].get_age() + 1);
        }
    }
    std::vector<std::vector<U8>> rx;   // one entry per received TC frame (CLTU-delimited on a real link)
    FwSizeType off = 18;
    for (U16 k = 0; k < nItems; k++) {
        FW_ASSERT(off + 3 <= len);
        const U8 dev = b[off];
        const U16 l = get<U16>(b + off + 1);
        const U8* d = b + off + 3;
        off += 3 + l;
        FW_ASSERT(off <= len);
        if (dev == DEV_RADIO_RX) {
            rx.emplace_back(d, d + l);
        } else if (dev == DEV_RADIO_STATUS) {
            m_radioFree = get<U16>(d);
            Sim::DevFrame& f = m_dev[dev];
            Sim::DevBytes bytes;
            for (U16 i = 0; i < l && i < DEV_MAX; i++) {
                bytes[i] = d[i];
            }
            f.set(true, 0, l, bytes);
        } else if (dev == DEV_SEU) {
            const U16 region = get<U16>(d);
            const U32 byteOff = get<U32>(d + 2);
            const U8 bit = d[6];
            if (region < 64 && g_seu[region].base != nullptr && byteOff < g_seu[region].len) {
                g_seu[region].base[byteOff] ^= static_cast<U8>(1U << (bit & 7));
            }
        } else {
            Sim::DevBytes bytes;
            const U16 n = (l < DEV_MAX) ? l : static_cast<U16>(DEV_MAX);
            for (U16 i = 0; i < n; i++) {
                bytes[i] = d[i];
            }
            m_dev[dev].set(true, 0, n, bytes);
        }
    }

    // uplink: each received frame is delivered separately (a corrupted frame cannot desync its neighbours)
    for (const std::vector<U8>& fr : rx) {
        m_bytesRx += static_cast<U32>(fr.size());
        Fw::Buffer buf = this->allocate_out(0, static_cast<FwSizeType>(fr.size()));
        if (buf.getData() != nullptr && buf.getSize() >= fr.size()) {
            std::memcpy(buf.getData(), fr.data(), fr.size());
            buf.setSize(static_cast<FwSizeType>(fr.size()));
            ComCfg::FrameContext ctx;
            this->dataOut_out(0, buf, ctx);
        } else {
            this->log_WARNING_HI_UplinkAllocFailed(static_cast<U32>(fr.size()));
        }
    }
    // low-rate time mark for ground clock correlation (events use the highest-priority downlink queue)
    if (m_tick % 100 == 0) {
        this->log_ACTIVITY_LO_TimeMark(m_tick);
    }

    // radio flow control: modem reported free slots for this tick
    m_txThisTick = 0;
    if (!m_primed) {
        m_primed = true;
        this->log_ACTIVITY_HI_SimLinkUp(m_tick);
        { Fw::Success ok = Fw::Success::SUCCESS; this->comStatusOut_out(0, ok); }
    } else {
        releaseRadioStatus();
    }

    // run one FSW tick: rate groups + every queued message, deterministically
    Os::RawTime cycleStart;
    (void)cycleStart.now();
    this->cycleOut_out(0, cycleStart);
    Os::Coop::Scheduler::Stats st = Os::Coop::Scheduler::instance().runUntilIdle(MAX_ROUNDS);

    this->tlmWrite_TickCount(static_cast<U32>(m_tick));
    this->tlmWrite_RadioFramesTx(m_framesTx);
    this->tlmWrite_RadioBytesRx(m_bytesRx);
    this->tlmWrite_RadioFreeSlots(m_radioFree);
    this->tlmWrite_WdogStrokes(m_wdogStrokes);
    this->tlmWrite_ClockAdjUs(m_clockAdjNs / 1000);
    // telemetry writes above may enqueue nothing (TlmChan stores synchronously); drain anyway
    Os::Coop::Scheduler::Stats st2 = Os::Coop::Scheduler::instance().runUntilIdle(MAX_ROUNDS);

    // DONE: commands, radio frames, watchdog, scheduler stats (host log only)
    std::vector<U8> m;
    m.push_back(MSG_DONE);
    put<U64>(m, m_tick);
    U16 n = 0;
    const FwSizeType nPos = m.size();
    put<U16>(m, 0);
    for (U32 dev = 0; dev < 256; dev++) {
        if (m_outValid[dev]) {
            m.push_back(static_cast<U8>(dev));
            const U16 l = m_out[dev].get_len();
            put<U16>(m, l);
            for (U16 i = 0; i < l; i++) {
                m.push_back(m_out[dev].get_data()[i]);
            }
            m_outValid[dev] = false;
            n++;
        }
    }
    for (const std::vector<U8>& f : m_txFrames) {
        m.push_back(DEV_RADIO_TX);
        put<U16>(m, static_cast<U16>(f.size()));
        m.insert(m.end(), f.begin(), f.end());
        n++;
    }
    m_txFrames.clear();
    for (const std::vector<U8>& p : m_egse) {
        m.push_back(DEV_EGSE);
        put<U16>(m, static_cast<U16>(p.size()));
        m.insert(m.end(), p.begin(), p.end());
        n++;
    }
    m_egse.clear();
    m.push_back(DEV_WDOG);
    put<U16>(m, 4);
    put<U32>(m, m_wdogStrokes);
    n++;
    Os::Coop::Scheduler& s = Os::Coop::Scheduler::instance();
    m.push_back(DEV_SCHED);
    put<U16>(m, static_cast<U16>(12 + 2 + 8 * s.numTasks()));
    put<U32>(m, st.rounds + st2.rounds);
    put<U32>(m, st.slices + st2.slices);
    put<U32>(m, st2.pending_after);
    put<U16>(m, static_cast<U16>(s.numTasks()));
    for (FwSizeType i = 0; i < s.numTasks(); i++) {
        put<U64>(m, s.taskCpuNs(i));
    }
    s.resetCpu();
    n++;
    std::memcpy(m.data() + nPos, &n, sizeof(U16));
    return sendMsg(m);
}

void SimHub::releaseRadioStatus() {
    if (m_statusPending && m_txThisTick < m_radioFree) {
        m_statusPending = false;
        { Fw::Success ok = Fw::Success::SUCCESS; this->comStatusOut_out(0, ok); }
    }
}

// ----------------------------------------------------------------------- handlers
void SimHub::dataIn_handler(FwIndexType, Fw::Buffer& data, const ComCfg::FrameContext& context) {
    std::vector<U8> f(data.getData(), data.getData() + data.getSize());
    m_txFrames.push_back(std::move(f));
    m_txThisTick++;
    m_framesTx++;
    this->dataReturnOut_out(0, data, context);
    // Modem accepts another frame this tick only if it has room; otherwise the
    // success status is held until a later tick reports free space.
    if (m_txThisTick < m_radioFree) {
        { Fw::Success ok = Fw::Success::SUCCESS; this->comStatusOut_out(0, ok); }
    } else {
        m_statusPending = true;
    }
}

void SimHub::dataReturnIn_handler(FwIndexType, Fw::Buffer& data, const ComCfg::FrameContext&) {
    this->deallocate_out(0, data);
}

Sim::DevFrame SimHub::devRead_handler(FwIndexType, U8 dev) {
    return m_dev[dev];
}

void SimHub::devWrite_handler(FwIndexType, U8 dev, const Sim::DevFrame& frame) {
    m_out[dev] = frame;
    m_outValid[dev] = true;
}

void SimHub::timeGetPort_handler(FwIndexType, Fw::Time& time) {
    const U64 ns = static_cast<U64>(static_cast<I64>(m_obcNs) + m_clockAdjNs);
    time.set(TimeBase::TB_SC_TIME, 0, static_cast<U32>(ns / 1000000000ULL),
             static_cast<U32>((ns % 1000000000ULL) / 1000ULL));
}

void SimHub::CLOCK_ADJUST_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, I64 deltaUs) {
    m_clockAdjNs += deltaUs * 1000;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void SimHub::wdogStroke_handler(FwIndexType, U32) {
    m_wdogStrokes++;
}

void SimHub::egseIn_handler(FwIndexType, Fw::ComBuffer& data, U32) {
    m_egse.emplace_back(data.getBuffAddr(), data.getBuffAddr() + data.getSize());
}

}  // namespace Components

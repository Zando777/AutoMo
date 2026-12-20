#pragma once
#include <stdint.h>
#include <string.h>

// ESP32 and Pi wire format is little endian. Board packets use the STM32 XOR.
// Only the USB side uses CRC-16/CCITT-FALSE, initial value 0xffff.
namespace automo {
constexpr uint16_t boardMagic = 0xabcd, hostMagic = 0x3143, statusMagic = 0x3153;
constexpr uint32_t periodMs = 20, hostTimeout = 150, boardTimeout = 100;
enum Mode : uint8_t { Stop, Arm, Drive };
enum Flags : uint8_t { FeedbackOk = 1, Armed = 2 };
enum Fault : uint8_t { Boot, Disarmed, HostLost, BoardLost, Invalid, Running, NoEcho, BoardInhibited };

#pragma pack(push, 1)
struct Feedback {
    uint16_t magic;
    int16_t steer, speed, rpmR, rpmL, ticksR, ticksL, battery, temperature;
    uint16_t leds, check;
};
struct Command {
    uint16_t magic;
    int16_t steer, speed;
    uint16_t check;
};
struct Request {
    uint16_t magic;
    uint32_t token;
    uint8_t mode;
    int16_t steer, speed;
    uint16_t crc;
};
struct Status {
    uint16_t magic;
    uint32_t token;
    uint8_t flags, fault;
    uint16_t good, bad, rejected;
    Feedback board;
    uint16_t crc;
};
#pragma pack(pop)
static_assert(sizeof(Feedback)==22 && sizeof(Command)==8, "STM32 packet mismatch");
static_assert(sizeof(Request)==13 && sizeof(Status)==38, "Pi packet mismatch");

inline uint16_t crc16(const void *data, unsigned n) {
    auto p = static_cast<const uint8_t *>(data);
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= uint16_t(*p++) << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    return crc;
}
template<class T> uint16_t crcOf(const T &msg) { return crc16(&msg, sizeof(T)-2); }
inline bool valid(const Request &r) { return r.crc == crcOf(r); }
inline bool valid(const Feedback &f) {
    return uint16_t(f.magic ^ f.steer ^ f.speed ^ f.rpmR ^ f.rpmL ^ f.ticksR ^
            f.ticksL ^ f.battery ^ f.temperature ^ f.leds ^ f.check) == 0 &&
           f.ticksR >= 0 && f.ticksR < 9000 && f.ticksL >= 0 && f.ticksL < 9000;
}

// Slide after a failed candidate, even if a frame marker occurred inside it.
template<class T, uint16_t Magic> class Stream {
    uint8_t buf[sizeof(T)];
    unsigned used = 0;
public:
    bool push(uint8_t b, T &out, uint16_t &errors) {
        buf[used++] = b;
        while (used && (buf[0] != (Magic & 255) || (used >= 2 && buf[1] != (Magic >> 8)))) {
            --used;
            memmove(buf, buf+1, used);
        }
        if (used < sizeof(T)) return false;
        T candidate;
        memcpy(&candidate, buf, sizeof(T));
        if (valid(candidate)) {
            out = candidate;
            used = 0;
            return true;
        }
        ++errors;
        --used;
        memmove(buf, buf+1, used);
        return false;
    }
};

class Bridge {
    Stream<Feedback, boardMagic> feedback;
    Stream<Request, hostMagic> requests;
    Status status{};
    Command target{boardMagic, 0, 0, boardMagic};
    uint32_t lastGood = 0, lastHost = 0, lastEcho = 0;
    uint8_t pending = 0, consecutive = 0;
    bool armed = false;

    void stop(Fault fault) {
        armed = false;
        pending = 0;
        target = {boardMagic, 0, 0, boardMagic};
        status.fault = fault;
    }
public:
    explicit Bridge(uint32_t seed) { status.magic = statusMagic; status.token = seed; }

    void expire(uint32_t now) {
        if (consecutive && now-lastGood >= boardTimeout) {
            consecutive = 0;
            stop(BoardLost);
        }
        if (armed && now-lastHost >= hostTimeout) stop(HostLost);
        if (armed && now-lastEcho >= 200) stop(NoEcho);
    }
    void boardByte(uint8_t b, uint32_t now) {
        expire(now);
        if (!feedback.push(b, status.board, status.bad)) return;
        ++status.good;
        lastGood = now;
        // AutoMo FOC overlay reserves the top LED bits for inhibit and fault.
        if (status.board.leds & 0xc000) {
            consecutive = 0;
            stop(BoardInhibited);
            return;
        }
        if (consecutive < 3) ++consecutive;
        // The FOC firmware echoes both input commands before mixing.
        if (status.board.steer == target.steer && status.board.speed == target.speed)
            lastEcho = now;
    }
    void hostByte(uint8_t b, uint32_t now) {
        expire(now);
        Request r;
        if (!requests.push(b, r, status.rejected)) return;
        // Accept a reply once, for one of the last three 50 Hz status packets.
        uint32_t age = status.token - r.token;
        if (age >= pending) { ++status.rejected; return; }
        pending = uint8_t(age);
        if (r.mode == Stop) {
            if (armed) stop(Disarmed);
            return;
        }
        if (consecutive < 3) { stop(BoardLost); return; }
        if (r.mode == Arm && !r.steer && !r.speed && !armed &&
            !status.board.speed && !status.board.steer) {
            armed = true;
            lastHost = lastEcho = now;
            status.fault = Running;
        } else if (r.mode == Drive && armed &&
                   r.steer >= -40 && r.steer <= 40 && r.speed >= -25 && r.speed <= 25) {
            lastHost = now;
            target = {boardMagic, r.steer, r.speed, uint16_t(boardMagic ^ r.steer ^ r.speed)};
        } else {
            ++status.rejected;
            stop(Invalid);
        }
    }
    Command command(uint32_t now) { expire(now); return target; }
    Status report(uint32_t now) {
        expire(now);
        ++status.token;
        if (pending < 3) ++pending;
        status.flags = (consecutive == 3 ? FeedbackOk : 0) | (armed ? Armed : 0);
        status.crc = crcOf(status);
        return status;
    }
};
}

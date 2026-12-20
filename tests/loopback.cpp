// Bench-free loopback. Compile the actual MCU parsers and command shaper together.
// Does not simulate the inverter, motor, braking or physical traction.
#include "automo.h"
#include "bridge.h"
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
using namespace automo;

static void bytes(AmStream &rx, AmInput &in, Command cmd, uint32_t t) {
    auto data = reinterpret_cast<uint8_t*>(&cmd);
    for (unsigned j=0; j<sizeof(cmd); ++j) am_rx(&rx,&in,data[j],t);
}

static void idle_test() {
    const uint32_t timeout = 30u * 60000u;
    uint32_t now = 0xffff0000u, last = now;
    // Two idle periods of slow motion, including a turn and HAL tick wrap.
    for (uint32_t t = 0; t < 2 * timeout; t += 20) {
        now += 20;
        assert(!am_idle_expired(&last, now, timeout, 1, t < timeout ? 1 : 0,
                                t < timeout ? 0 : -1));
    }
    assert(!am_idle_expired(&last, now + timeout - 1, timeout, 1, 0, 0));
    assert(am_idle_expired(&last, now + timeout, timeout, 1, 0, 0));
    assert(am_idle_expired(&last, now + timeout, timeout, 0, 45, 45));
}

static void gate_test() {
    AmStream rx{};
    AmInput in{};
    Command zero{boardMagic,0,0,boardMagic}, drive{boardMagic,0,10,boardMagic^10};
    bytes(rx,in,drive,0);
    assert(!am_ready(&in,0));
    for (int j=0;j<4;++j) bytes(rx,in,zero,10);
    assert(!am_ready(&in,10));
    bytes(rx,in,zero,30);
    bytes(rx,in,zero,50);
    assert(am_ready(&in,50));
    am_rx(&rx,&in,0xcd,51);
    bytes(rx,in,drive,52);
    assert(in.speed==10);
    for (int i=0;i<64;++i) {
        Command bad = drive;
        reinterpret_cast<uint8_t*>(&bad)[i/8] ^= 1u << (i%8);
        bytes(rx,in,bad,70+i);
        assert(in.last==52);
    }
    assert(!am_ready(&in,172));
    bytes(rx,in,drive,173);
    assert(!am_ready(&in,173));
    for (int steer=-40;steer<=40;++steer) for (int speed=-25;speed<=25;++speed) {
        AmRamp pos{}, neg{};
        int16_t left,right,il,ir;
        for (int t=5;t<=600;t+=5) {
            am_mix(&pos,steer,speed,t,&left,&right);
            am_mix(&neg,-steer,-speed,t,&il,&ir);
            assert(left==-il && right==-ir && abs(left)<=45 && abs(right)<=45);
        }
        assert(abs(2*left-2*speed-steer)<=1 && abs(2*right-2*speed+steer)<=1);
        am_mix(&pos,0,0,605,&left,&right);
        assert(!left && !right);
    }
}

int main(int argc, char **argv) {
    gate_test();
    idle_test();
    unsigned seconds = argc==2 ? std::strtoul(argv[1],nullptr,10) : 0;
    unsigned cycles = seconds ? seconds * 50 : 250000;
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    AmStream rx{};
    AmInput in{};
    AmRamp ramp{};
    Bridge bridge(0xfffff000);
    unsigned faults=0, moving=0;
    bool wasArmed = false;
    for (unsigned i=0;i<cycles;++i) {
        if (seconds) std::this_thread::sleep_until(start+std::chrono::milliseconds(20ull*i));
        uint32_t now = 0xffff0000u + i*20u;
        unsigned phase=i%1000;
        bool hostLost=phase>=200 && phase<220;
        bool badFeedback=phase>=400 && phase<420;
        bool txLost=phase>=600 && phase<620;
        bool motorFault=phase>=800 && phase<820;
        auto c = bridge.command(now);
        if (!txLost) bytes(rx,in,c,now);
        bool ok=am_ready(&in,now) && !motorFault;
        int16_t speed = ok ? in.speed : 0, steer = ok ? in.steer : 0;
        for (int k=0;k<4;++k) {
            int16_t left,right;
            am_mix(&ramp,steer,speed,now+k*5,&left,&right);
            assert(abs(left)<=45 && abs(right)<=45);
            if (!ok) assert(!left && !right);
        }
        Feedback f{boardMagic,steer,speed,0,0,0,0,3740,230,
                   uint16_t(ok ? 0 : AM_INHIBIT),0};
        f.check = f.magic ^ f.steer ^ f.speed ^ f.battery ^ f.temperature ^ f.leds;
        if (badFeedback) f.check ^= 8;
        for (size_t j=0;j<sizeof(f);++j)
            bridge.boardByte(reinterpret_cast<uint8_t*>(&f)[j],now);
        auto s = bridge.report(now);
        assert(s.crc==crcOf(s));
        if (wasArmed && !(s.flags & Armed)) ++faults;
        wasArmed = s.flags & Armed;
        if (s.flags & Armed) ++moving;
        if (phase%200>=10 && phase%200<20 && phase>=200)
            assert(!(s.flags & Armed) && !c.steer && !c.speed);
        if (phase%200>=40 && phase%200<190) assert(s.flags & Armed);
        if (!hostLost) {
            Request req{hostMagic,s.token,Stop,0,0,0};
            if (s.flags & Armed) {
                req.mode=Drive;
                req.speed=int((i/23)%41)-20;
                req.steer=int((i/37)%71)-35;
            } else if (s.flags & FeedbackOk && !txLost && !badFeedback && !motorFault) {
                req.mode=Arm; // Test fixture explicitly rearms after each fault.
            }
            req.crc=crcOf(req);
            for (size_t j=0;j<sizeof(req);++j)
                bridge.hostByte(reinterpret_cast<uint8_t*>(&req)[j],now+1);
        }
        if ((i+1)%15000==0 || i+1==cycles) {
            printf("%u cycles, %u injected stops, %u armed cycles\n",i+1,faults,moving);
            fflush(stdout);
        }
    }
    assert(faults >= (cycles/1000)*4);
}

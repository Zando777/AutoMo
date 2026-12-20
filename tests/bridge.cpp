#include "bridge.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <random>
using namespace automo;

static Feedback sample(int steer=0, int speed=0) {
    Feedback f{boardMagic, int16_t(steer), int16_t(speed), -12, 13, 8999, 2, 3900, int16_t(boardMagic), 0, 0};
    f.check = f.magic ^ f.steer ^ f.speed ^ f.rpmR ^ f.rpmL ^ f.ticksR ^
              f.ticksL ^ f.battery ^ f.temperature ^ f.leds;
    return f;
}

static void feed(Bridge &b, uint32_t t, Feedback f) {
    for (size_t i=0; i<sizeof(f); ++i)
        b.boardByte(reinterpret_cast<uint8_t*>(&f)[i], t);
}
static void send(Bridge &b, uint32_t t, Status s, Mode m, int steer=0, int speed=0, int bit=-1) {
    assert(s.crc == crcOf(s));
    Request r{hostMagic, s.token, m, int16_t(steer), int16_t(speed), 0};
    r.crc = crcOf(r);
    auto p = reinterpret_cast<uint8_t*>(&r);
    if (bit >= 0) p[bit/8] ^= (1u << (bit%8));
    for (size_t i=0; i<sizeof(r); ++i) b.hostByte(p[i], t);
}
static void zero(Bridge &b, uint32_t t) {
    auto c = b.command(t);
    assert(!c.speed && !c.steer && c.check == boardMagic);
}
static void ready(Bridge &b, uint32_t t) {
    feed(b, t, sample()); feed(b, t, sample()); feed(b, t, sample());
    auto s = b.report(t);
    assert(s.flags == FeedbackOk);
    send(b,t,s,Arm);
    assert(b.report(t).flags == (Armed|FeedbackOk));
}
int main(int argc, char**argv) {
    assert(crc16("123456789",9)==0x29b1);
    Bridge b(0xfffffffe);
    zero(b,0);
    send(b,0,b.report(0),Arm);
    assert(!b.report(0).flags);
    ready(b,10);
    auto s = b.report(10);
    send(b,10,s,Drive,-8,12);
    send(b,11,s,Drive,5,22);
    assert(b.command(11).speed == 12 && b.command(11).steer == -8);
    assert(b.report(12).rejected == 1);
    auto corrupt = sample();
    corrupt.check ^= 1;
    feed(b,105,corrupt);
    zero(b,110);
    assert(b.report(111).fault == BoardLost);
    ready(b,120);
    send(b,120,b.report(120),Drive,4,5);
    feed(b,200,sample(4,5));
    zero(b,270);
    assert(b.report(270).fault == HostLost);
    ready(b,300);
    for (int i=0;i<10;++i) {
        send(b,300+i*20,b.report(300+i*20),Drive,3,11);
        feed(b,301+i*20,sample());
    }
    zero(b,500);
    assert(b.report(500).fault == NoEcho);
    ready(b,510);
    send(b,510,b.report(510),Drive,0,26);
    zero(b,510);
    assert(b.report(510).fault == Invalid);
    for (unsigned bit=0;bit<sizeof(Request)*8;++bit) {
        Bridge test(0);
        ready(test,0);
        send(test,10,test.report(10),Drive,0,6,bit);
        zero(test,11);
    }
    // Losing any single byte must not refresh feedback. Recover at next good frame.
    for (unsigned i=0;i<sizeof(Feedback);++i) {
        Bridge test(5);
        auto f = sample(1,3);
        for (size_t j=0;j<sizeof(f);++j)
            if (j!=i) test.boardByte(reinterpret_cast<uint8_t*>(&f)[j],0);
        feed(test,1,sample()); feed(test,2,sample());
        assert(test.report(2).good == 2);
    }

    std::mt19937 rng(42);
    unsigned rounds = argc==2 ? std::strtoul(argv[1],nullptr,10) : 10000;
    for (unsigned i=0; i<rounds; ++i) {
        Bridge test(rng());
        uint32_t t = (i%2) ? 0xfffffff0u : rng();
        for (unsigned j=0;j<40;++j) {
            test.boardByte(rng(),t);
            test.hostByte(rng(),t);
        }
        zero(test,t);
        ready(test,t);
        int steer = int(rng()%81)-40, speed = int(rng()%51)-25;
        send(test,t,test.report(t),Drive,steer,speed);
        assert(test.command(t).steer==steer && test.command(t).speed==speed);
        auto stale = test.report(t);
        for (int j=1;j<=4;++j) {
            feed(test,t+j*20,sample(steer,speed));
            test.report(t+j*20);
        }
        send(test,t+81,stale,Drive,1,1);
        assert(test.report(t+81).rejected>=1);
        zero(test,t+150);
        send(test,t+151,test.report(t+151),Drive,3,10);
        zero(test,t+151);
    }
    printf("ESP32 protocol and watchdog tests passed (%u randomized trials)\n", rounds);
}

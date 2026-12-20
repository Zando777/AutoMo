// C ABI for the Python PTY test. No hardware access.
#include "bridge.h"
using namespace automo;
static Bridge bridge(42);
extern "C" void tick(uint32_t now, uint8_t *out, bool feedback, uint8_t *command) {
    auto c = bridge.command(now);
    memcpy(command, &c, sizeof(c));
    if (feedback) {
        Feedback f{boardMagic,c.steer,c.speed,0,0,1,1,3820,300,0,0};
        f.check = f.magic ^ f.steer ^ f.speed ^ f.battery ^ f.temperature;
        for (size_t j=0;j<sizeof(f);++j)
            bridge.boardByte(reinterpret_cast<uint8_t*>(&f)[j],now);
    }
    auto s = bridge.report(now);
    memcpy(out,&s,sizeof(s));
}
extern "C" void receive(uint32_t now, const uint8_t *data, int n) {
    for (int i=0;i<n;++i) bridge.hostByte(data[i],now);
}

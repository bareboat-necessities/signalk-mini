#include "ais_replay.hpp"
// Synthetic 168-bit type 1 AIS reports, varying only MMSI.
static std::string position_report(unsigned mmsi) {
    const uint64_t first42 = ((1ULL << 32) | mmsi) << 4;
    std::string payload(28, '0');
    for (int i = 0; i < 7; ++i) {
        const unsigned v = (first42 >> (36 - 6 * i)) & 63;
        payload[i] = static_cast<char>(v + (v < 40 ? 48 : 56));
    }
    return "AIVDM,1,1,,A," + payload + ",0";
}
int main() {
    {
        // Type 5 fixture from tests/test_nmea_ais_interleaved.cpp, split across input IDs.
        Feed f;
        require(f.send("AIVDM,2,1,7,B,51mg=5@2Fe3t<4hk7;=@E=B1HE=<Dh000000,0",10,'!'));
        f.send("AIVDM,2,2,7,B,000U1PR347?os;B0DPSlP00000000000000,2",11,'!');
        check(!f.store.model().ais.static_voyage.mmsi.valid,
              "Shared input rejects AIS fragments from different sources");
    }
    {
        Feed f;
        for (unsigned i=0; i<17; ++i) require(f.send(position_report(200000000+i), 10, '!'));
        const auto& table = f.store.model().ais.targets;
        unsigned occupied = 0;
        for (const auto& target : table.targets) occupied += target.occupied;
        std::printf("After 17 different MMSIs, %u targets remain\n", occupied);
        check(occupied == 17, "Chart traffic store retains all 17 recent targets");
    }
    return risks ? 1 : 0;
}


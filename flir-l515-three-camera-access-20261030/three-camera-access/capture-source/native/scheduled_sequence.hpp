#pragma once
#include <algorithm>
#include <cstdint>
#include <stdexcept>

// Missing transport frames are explicit gaps, never inferred image contents.
// A subsequent frame is usable only if its CRC-verified sensor ID and timestamp
// advance by the exact same number of independently scheduled exposures.
class ScheduledSequence {
    uint64_t next=0,previous_id=0,lost=0;
public:
    uint64_t accept(uint64_t id,uint64_t timestamp,uint64_t first,uint64_t period,
                    uint64_t window,uint64_t count) {
        if(!period || window>=period || timestamp<first)
            throw std::runtime_error("Ambiguous or invalid scheduled exposure window");
        const auto index=(timestamp-first)/period;
        if(index>=count || timestamp-first-index*period>window || index<next)
            throw std::runtime_error("Sensor timestamp does not match a fresh scheduled exposure");
        if((next && (id<=previous_id || id-previous_id!=index-next+1)) || (!next && index!=0))
            throw std::runtime_error("Sensor ID advance disagrees with scheduled exposure advance");
        const auto gap=index-next;
        if(gap>4 || lost+gap>std::max<uint64_t>(2,(index+100)/100))
            throw std::runtime_error("Missing-frame budget exceeded (4 consecutive, 1 percent with 2-frame startup allowance)");
        lost+=gap;next=index+1;previous_id=id;return index;
    }
    uint64_t missing() const {return lost;}
};

#pragma once
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

// Bounded evidence for quarantining only exact replays, never unknown frames.
struct VerifiedFrameRecord {
    uint64_t id, timestamp;
    std::vector<uint8_t> pixels;
};
class VerifiedFrameHistory {
    std::deque<VerifiedFrameRecord> records;
public:
    const VerifiedFrameRecord* find(uint64_t id) const {
        for (const auto& r:records) if (r.id==id) return &r;
        return nullptr;
    }
    bool exact(uint64_t id,uint64_t timestamp,const void* data,size_t size) const {
        const auto* r=find(id);
        return r && (!size || data) && r->timestamp==timestamp && r->pixels.size()==size &&
            std::memcmp(r->pixels.data(),data,size)==0;
    }
    void remember(uint64_t id,uint64_t timestamp,const void* data,size_t size) {
        if(records.size()==32) records.pop_front();
        const auto* p=static_cast<const uint8_t*>(data);
        records.push_back({id,timestamp,std::vector<uint8_t>(p,p+size)});
    }
};

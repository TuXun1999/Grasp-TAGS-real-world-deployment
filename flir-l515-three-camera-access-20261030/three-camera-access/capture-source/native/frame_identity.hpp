#pragma once
#include <cstdint>
#include <stdexcept>

// Sensor payload identity is usable only with a verified image/chunk CRC.
// Never repair pixels or infer exposure time from arrival/sequence position.
struct FrameIdentity { uint64_t id, timestamp; bool header_corrected; };
// Transport block IDs restart with acquisition; sensor frame IDs can persist.
// Establish their normal counter offset once, then detect deviations from it.
class HeaderCounterRelation {
    bool initialized=false;
    uint64_t offset=0;
public:
    bool mismatch(uint64_t header_id,uint64_t header_ts,uint64_t sensor_id,uint64_t sensor_ts) {
        if(!initialized){
            if(header_ts!=sensor_ts)throw std::runtime_error("Cannot establish initial transport/sensor timestamp relation");
            offset=sensor_id-header_id;initialized=true;
        }
        return sensor_id-header_id!=offset || header_ts!=sensor_ts;
    }
};
inline FrameIdentity payload_identity(uint64_t header_id,uint64_t header_ts,
                                     int64_t chunk_id,int64_t chunk_ts,
                                     bool has_chunks,bool crc_ok) {
    if(!has_chunks || !crc_ok || chunk_id<0 || chunk_ts<0)
        throw std::runtime_error("Missing or invalid sensor identity/CRC");
    return {uint64_t(chunk_id),uint64_t(chunk_ts),
            header_id!=uint64_t(chunk_id) || header_ts!=uint64_t(chunk_ts)};
}

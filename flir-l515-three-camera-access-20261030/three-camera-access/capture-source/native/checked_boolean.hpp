#pragma once
#include <stdexcept>
#include <string>

// Compare typed values, never vendor-specific ToString spellings. In particular,
// an already-enabled, read-only CRC node does not need a write.
template<class Read, class Write>
inline void checked_boolean(Read read, Write write, bool wanted, const std::string& label) {
    if (read() == wanted) return;
    write(wanted);
    if (read() != wanted)
        throw std::runtime_error(label + ": boolean readback mismatch (expected " +
                                 (wanted ? "1" : "0") + ")");
}

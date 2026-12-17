#ifndef NUCLEUS_SYSTEM_HPP
#define NUCLEUS_SYSTEM_HPP

#include <nucleus/result.hpp>

namespace nucleus {

// Process-level glue to the PS3 system software (XMB exit requests).
namespace System {

// Registers the sysutil callback. Call once at startup.
Result init();

// Pumps sysutil callbacks; call once per frame.
void pollEvents();

// True once the user chose "Quit Game" from the XMB.
bool quitRequested();

void shutdown();

} // namespace System
} // namespace nucleus

#endif

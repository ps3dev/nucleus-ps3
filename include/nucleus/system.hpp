/*! \file nucleus/system.hpp
\brief Process-level glue to the PS3 system software.
*/

#ifndef NUCLEUS_SYSTEM_HPP
#define NUCLEUS_SYSTEM_HPP

#include <nucleus/result.hpp>

namespace nucleus {

/*! \brief Process-level glue to the PS3 system software: exit requests from the XMB.

Application calls these itself; use them only in a program with a main loop of its own.
*/
namespace System {

/*! \brief Registers the sysutil callback.

Call it once at startup.

\return Result::Ok, ErrAlreadyInitialized, or ErrSysutil when the callback could not be registered.
*/
Result init();

/*! \brief Runs the pending sysutil callbacks; call it once per frame. */
void pollEvents();

/*! \brief Whether the user chose "Quit Game" in the XMB.

\return True from the moment pollEvents() saw the request.
*/
bool quitRequested();

/*! \brief Unregisters the sysutil callback. */
void shutdown();

} // namespace System
} // namespace nucleus

#endif

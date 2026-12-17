#include <nucleus/system.hpp>

#include <sysutil/sysutil.h>

namespace nucleus {
namespace System {

namespace {

constexpr s32 kCallbackSlot = 0;

volatile bool gQuitRequested = false;
bool gRegistered = false;

void sysutilCallback(u64 status, u64 /*param*/, void * /*usrdata*/)
{
	if (status == SYSUTIL_EXIT_GAME)
		gQuitRequested = true;
}

} // namespace

Result init()
{
	if (gRegistered)
		return Result::ErrAlreadyInitialized;
	if (sysUtilRegisterCallback(kCallbackSlot, sysutilCallback, nullptr) != 0)
		return Result::ErrSysutil;
	gRegistered = true;
	return Result::Ok;
}

void pollEvents()
{
	sysUtilCheckCallback();
}

bool quitRequested()
{
	return gQuitRequested;
}

void shutdown()
{
	if (!gRegistered)
		return;
	sysUtilUnregisterCallback(kCallbackSlot);
	gRegistered = false;
}

} // namespace System
} // namespace nucleus

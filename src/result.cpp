#include <nucleus/result.hpp>

namespace nucleus {

const char *resultString(Result r)
{
	switch (r) {
	case Result::Ok:					return "ok";
	case Result::ErrAlreadyInitialized:	return "already initialized";
	case Result::ErrNotInitialized:		return "not initialized";
	case Result::ErrHostAlloc:			return "host buffer allocation failed";
	case Result::ErrRsxInit:			return "rsxInit failed";
	case Result::ErrNoResolution:		return "no usable video resolution";
	case Result::ErrVideoConfigure:		return "video configuration failed";
	case Result::ErrRsxAlloc:			return "RSX memory allocation failed";
	case Result::ErrSysutil:			return "sysutil callback registration failed";
	case Result::ErrPadInit:			return "pad initialization failed";
	case Result::ErrShaderCompile:		return "shader compilation failed";
	case Result::ErrInvalidArgument:	return "invalid argument";
	case Result::ErrFileRead:			return "file could not be read";
	case Result::ErrFileWrite:			return "file could not be written";
	case Result::ErrNotInBuild:			return "not in this build (NUCLEUS_PROFILE)";
	case Result::ErrDecode:				return "image could not be decoded";
	case Result::ErrInvalidData:		return "invalid or unsupported file data";
	case Result::ErrOutOfMemory:		return "out of memory";
	case Result::ErrSpu:				return "SPU job queue error";
	}
	return "unknown error";
}

} // namespace nucleus

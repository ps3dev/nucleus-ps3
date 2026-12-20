#ifndef NUCLEUS_RESULT_HPP
#define NUCLEUS_RESULT_HPP

namespace nucleus {

// Error reporting without exceptions: every fallible call returns a Result.
enum class Result {
	Ok = 0,
	ErrAlreadyInitialized,
	ErrNotInitialized,
	ErrHostAlloc,		// host (main memory) buffer for RSX could not be allocated
	ErrRsxInit,			// rsxInit failed
	ErrNoResolution,	// no supported video resolution available
	ErrVideoConfigure,	// videoConfigure / videoGetState failed
	ErrRsxAlloc,		// RSX local memory exhausted
	ErrSysutil,			// sysutil callback registration failed
	ErrPadInit,			// ioPadInit failed
	ErrShaderCompile,	// Cg compilation failed (log printed to TTY)
	ErrInvalidArgument,
	ErrFileRead,
	ErrOutOfMemory,		// main memory (malloc) or a fixed pool exhausted
	ErrDecode,			// image data could not be decoded (details printed to TTY)
	ErrInvalidData,		// file data is malformed or of an unsupported version (details printed to TTY)
	ErrSpu,				// SPU setup or an SPU job failed (MARS error printed to TTY)
	ErrFileWrite,
	ErrNotInBuild,		// a development feature this build leaves out (see nucleus/debug.hpp)
};

const char *resultString(Result r);

inline bool ok(Result r) { return r == Result::Ok; }

} // namespace nucleus

#endif

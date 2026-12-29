/*! \file nucleus/result.hpp
\brief Error reporting without exceptions.
*/

#ifndef NUCLEUS_RESULT_HPP
#define NUCLEUS_RESULT_HPP

namespace nucleus {

/*! \brief What a call that can fail returns.

The engine is built without exceptions: every fallible call returns a Result. Details beyond the
code are printed to the TTY where the values below say so.
*/
enum class Result {
	Ok = 0,	/*!< \brief Success. */
	ErrAlreadyInitialized,	/*!< \brief init() was called twice without releasing in between. */
	ErrNotInitialized,	/*!< \brief The object, or one it needs, is not initialized yet. */
	ErrHostAlloc,	/*!< \brief Host (main memory) buffer for RSX could not be allocated. */
	ErrRsxInit,	/*!< \brief rsxInit failed. */
	ErrNoResolution,	/*!< \brief No supported video resolution available. */
	ErrVideoConfigure,	/*!< \brief videoConfigure / videoGetState failed. */
	ErrRsxAlloc,	/*!< \brief RSX local memory exhausted. */
	ErrSysutil,	/*!< \brief Sysutil callback registration failed. */
	ErrPadInit,	/*!< \brief ioPadInit failed. */
	ErrShaderCompile,	/*!< \brief Cg compilation failed (log printed to TTY). */
	ErrInvalidArgument,	/*!< \brief An argument is out of range or makes no sense. */
	ErrFileRead,	/*!< \brief A file could not be opened or read. */
	ErrOutOfMemory,	/*!< \brief Main memory (malloc) or a fixed pool exhausted. */
	ErrDecode,	/*!< \brief Image data could not be decoded (details printed to TTY). */
	ErrInvalidData,	/*!< \brief File data is malformed or of an unsupported version (details printed to TTY). */
	ErrSpu,	/*!< \brief SPU setup or an SPU job failed (MARS error printed to TTY). */
	ErrFileWrite,	/*!< \brief A file could not be created or written. */
	ErrNotInBuild,	/*!< \brief A profile build's feature, which this build leaves out (see nucleus/profile.hpp). */
};

/*! \brief The name of a Result, for messages.

\param r The result to name.
\return A static string, never nullptr.
*/
const char *resultString(Result r);

/*! \brief Whether a call succeeded.

\param r The call's result.
\return True for Result::Ok, false for every error.
*/
inline bool ok(Result r) { return r == Result::Ok; }

} // namespace nucleus

#endif

/* Stand-in for libspumars', for the tests on the PC (host/fake_jobs.cpp runs the jobs). */
#ifndef TEST_MARS_JOB_H
#define TEST_MARS_JOB_H
#include <stdint.h>
#define MARS_JOB_LS_MAX			0x3a200
typedef struct marsJob {
	uint64_t program;		/* the job's marsJobMain */
	uint64_t in;
	uint32_t in_bytes;
	uint32_t scratch_bytes;
	uint64_t pad;
	uint64_t data[];		/* its own */
} marsJob;
typedef struct marsJobEnv {
	void *in;
	void *scratch;
} marsJobEnv;
#define MARS_JOB_USER_DATA(job)	((const void *)(job)->data)
#ifdef __cplusplus
extern "C"
#endif
void marsJobMain(const marsJobEnv *env, const marsJob *job);
#endif

#ifndef NUCLEUS_SPU_LABEL_JOB_H
#define NUCLEUS_SPU_LABEL_JOB_H

/*
 * The label job (BuiltinJobs::Id::Label), shared by the PPU and the SPU: synchronizes SPU jobs
 * with the GPU or the PPU through a 32-bit word. No inputs.
 *
 * NUCLEUS_LABEL_WAIT: polls the word by DMA until it reaches value (wrap-safe: word - value >= 0
 * as signed). Followed by a barrier, it holds back the jobs after it. The word is a GPU label
 * (Renderer::gpuWriteLabel) or one in main memory (Renderer::gpuWriteHostWord). Gives up after
 * about max_polls polls and fails with
 * NUCLEUS_LABEL_TIMEOUT. Puts the polls it made and how long it waited to report_ea, when not 0
 * (16 bytes): at the end, and every 1024 polls while it waits.
 *
 * NUCLEUS_LABEL_SIGNAL: writes value to the word, a GPU label (Renderer::labelAddress) or main
 * memory. After a barrier, it tells the GPU that the jobs before it finished
 * (Renderer::gpuWaitLabel).
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NUCLEUS_LABEL_WAIT		0
#define NUCLEUS_LABEL_SIGNAL	1

#define NUCLEUS_LABEL_TIMEOUT	0x4c42	/* marsJobFail error of a wait that gave up */

typedef struct NucleusLabelParams {
	uint64_t label_ea;		/* the word: 4-byte aligned */
	uint64_t report_ea;		/* WAIT: 16-byte aligned, or 0 */
	uint32_t op;			/* NUCLEUS_LABEL_* */
	uint32_t value;
	uint32_t max_polls;		/* WAIT: 0 for 1000000 (about two seconds) */
	uint32_t pad;
} NucleusLabelParams;

/* what a WAIT job puts to report_ea */
typedef struct NucleusLabelReport {
	uint32_t polls;			/* label reads until it reached value: 1 when it already had */
	uint32_t label;			/* the label as last read */
	uint32_t ticks;			/* SPU time it waited (decrementer ticks, 79.8 MHz) */
	uint32_t timeout;		/* 1: it gave up */
} __attribute__((aligned(16))) NucleusLabelReport;

#ifdef __cplusplus
}
#endif

#endif

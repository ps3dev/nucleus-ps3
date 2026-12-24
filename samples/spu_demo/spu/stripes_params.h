#ifndef SPU_DEMO_STRIPES_PARAMS_H
#define SPU_DEMO_STRIPES_PARAMS_H

/*
 * spu_demo's own SPU job, shared by the PPU and the SPU: fills rows of a texture with diagonal
 * stripes that move with the frame, and puts them to out_ea. A band written in another frame
 * than its neighbours shows as a jag in the stripes.
 *
 * Synchronized with the GPU without barriers (nucleus_sync.h in nucleus' spu/): it writes its band, then adds 1
 * to the frame's counter; the job that brings it to jobs writes value to spu_label_ea, which the
 * GPU waits for. The texture it writes was last drawn Renderer::kFramesInFlight frames ago, which
 * the renderer waited for before the PPU submitted the job: it need not ask the GPU.
 *
 * Reads the word at gpu_signal_ea and the GPU label at gpu_label_ea once, for the report (what the
 * GPU wrote there by then).
 */

#include <stdint.h>

/* what a job puts to report_ea */
typedef struct StripesReport {
	uint32_t ran;			/* 1 */
	uint32_t word;			/* the word at gpu_signal_ea */
	uint32_t label;			/* the label at gpu_label_ea */
	uint32_t pad;
} __attribute__((aligned(16))) StripesReport;

typedef struct StripesParams {
	uint64_t out_ea;		/* the band's first row in the texture: 16-byte aligned */
	uint64_t gpu_signal_ea;	/* a word in main memory the GPU writes (Renderer::gpuWriteHostWord) */
	uint64_t gpu_label_ea;	/* a GPU label the GPU writes (Renderer::gpuWriteLabel) */
	uint64_t spu_label_ea;
	uint64_t counter_ea;	/* the frame's counter, 0 at the submit: 128-byte line of its own */
	uint64_t report_ea;		/* 16 bytes for this job: 1, the word at gpu_signal_ea, the label at
							   gpu_label_ea; or 0 */
	uint32_t width;			/* pixels per row, a multiple of 4; width * rows * 4 at most 16 KB */
	uint32_t first_row;		/* the band's first row in the texture */
	uint32_t rows;
	uint32_t value;			/* the frame's label value; also moves the stripes */
	uint32_t jobs;			/* the frame's jobs on counter_ea */
	uint32_t pad;
} StripesParams;

#endif

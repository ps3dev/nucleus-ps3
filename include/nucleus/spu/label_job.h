/*! \file nucleus/spu/label_job.h
\brief The label job's parameters, shared by the PPU and the SPU.
*/

#ifndef NUCLEUS_SPU_LABEL_JOB_H
#define NUCLEUS_SPU_LABEL_JOB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief NucleusLabelParams::op: waits until the word reaches a value.

Polls the word by DMA until it reaches NucleusLabelParams::value (wrap-safe: word - value >= 0 as
signed). Followed by a barrier, it holds back the jobs after it. The word is a GPU label
(nucleus::Renderer::gpuWriteLabel) or one in main memory (nucleus::Renderer::gpuWriteHostWord).
Gives up after about NucleusLabelParams::max_polls polls and fails with #NUCLEUS_LABEL_TIMEOUT.
*/
#define NUCLEUS_LABEL_WAIT		0

/*! \brief NucleusLabelParams::op: writes the value to the word.

The word is a GPU label (nucleus::Renderer::labelAddress) or in main memory. After a barrier, it
tells the GPU that the jobs before it finished (nucleus::Renderer::gpuWaitLabel).
*/
#define NUCLEUS_LABEL_SIGNAL	1

/*! \brief The marsJobFail error of a wait that gave up. */
#define NUCLEUS_LABEL_TIMEOUT	0x4c42

/*! \brief Parameters of the label job (nucleus::BuiltinJobs::Id::Label).

It synchronizes SPU jobs with the GPU or the PPU through a 32-bit word. It has no inputs.
*/
typedef struct NucleusLabelParams {
	uint64_t label_ea;	/*!< \brief The word's address, 4-byte aligned. */

	/*! \brief #NUCLEUS_LABEL_WAIT: where a NucleusLabelReport goes, 16-byte aligned, or 0.

	It is written at the end, and every 1024 polls while the job waits.
	*/
	uint64_t report_ea;
	uint32_t op;		/*!< \brief #NUCLEUS_LABEL_WAIT or #NUCLEUS_LABEL_SIGNAL. */
	uint32_t value;		/*!< \brief What to wait for, or to write. */
	uint32_t max_polls;	/*!< \brief #NUCLEUS_LABEL_WAIT: 0 for 1000000 (about two seconds). */
	uint32_t pad;		/*!< \brief Not used. */
} NucleusLabelParams;

/*! \brief What a #NUCLEUS_LABEL_WAIT job writes to NucleusLabelParams::report_ea. */
typedef struct NucleusLabelReport {
	uint32_t polls;		/*!< \brief Reads until the word reached the value: 1 when it already had. */
	uint32_t label;		/*!< \brief The word as last read. */
	uint32_t ticks;		/*!< \brief SPU time it waited (decrementer ticks, 79.8 MHz). */
	uint32_t timeout;	/*!< \brief 1: it gave up. */
} __attribute__((aligned(16))) NucleusLabelReport;

#ifdef __cplusplus
}
#endif

#endif

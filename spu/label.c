/* The label job: waits for or writes a GPU label (nucleus/spu/label_job.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <nucleus/spu/label_job.h>
#include <nucleus_sync.h>

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusLabelParams *params = MARS_JOB_USER_DATA(job);
	static NucleusLabelReport report;
	const uint64_t ea = params->label_ea;

	if (ea & 3) {
		marsJobFail(env, NUCLEUS_LABEL_TIMEOUT);
		return;
	}

	if (params->op == NUCLEUS_LABEL_SIGNAL) {
		nucleus_write_label(ea, params->value);
		return;
	}

	{
		const uint32_t max_polls = params->max_polls ? params->max_polls : 1000000;
		const uint32_t start = spu_readch(SPU_RdDec);
		uint32_t polls = 0, label = 0, timeout = 0;

		/* in steps of 1024 polls, reporting progress after each */
		for (;;) {
			const uint32_t step = max_polls - polls < 1024 ? max_polls - polls : 1024;
			const uint32_t n = nucleus_wait_label(ea, params->value, step, &label);

			if (n) {
				polls += n;
				break;
			}
			polls += step;
			if (params->report_ea) {
				report.polls = polls;
				report.label = label;
				report.ticks = start - spu_readch(SPU_RdDec);
				report.timeout = 0;
				nucleus_put_wait(&report, params->report_ea, sizeof(report));
			}
			if (polls >= max_polls) {
				timeout = 1;
				marsJobFail(env, NUCLEUS_LABEL_TIMEOUT);
				break;
			}
		}
		if (params->report_ea) {
			report.polls = polls;
			report.label = label;
			report.ticks = start - spu_readch(SPU_RdDec);
			report.timeout = timeout;
			nucleus_put_wait(&report, params->report_ea, sizeof(report));
		}
	}
}

/* Stand-in for the SPU's, for the tests on the PC. DMA happens as late as it may: when the job
 * waits for its tag. Until then a buffer being loaded holds rubbish, so a missing wait shows. */
#ifndef TEST_SPU_MFCIO_H
#define TEST_SPU_MFCIO_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void test_dma(volatile void *ls, uint64_t ea, uint32_t bytes, uint32_t tag, int put);
void test_dma_wait(uint32_t mask);
extern uint32_t test_dma_mask;
#ifdef __cplusplus
}
#endif
#define mfc_getf(ls, ea, bytes, tag, tid, rid)	test_dma(ls, ea, bytes, tag, 0)
#define mfc_put(ls, ea, bytes, tag, tid, rid)	test_dma(ls, ea, bytes, tag, 1)
#define mfc_putf(ls, ea, bytes, tag, tid, rid)	test_dma(ls, ea, bytes, tag, 1)
#define mfc_write_tag_mask(mask)				(test_dma_mask = (mask))
#define mfc_read_tag_status_all()				test_dma_wait(test_dma_mask)
#define spu_read_decrementer()					0u
#endif

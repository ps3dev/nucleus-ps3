/* The MLAA job: smooths the edges of the finished picture, a band of rows at a time
 * (src/mlaa_params.h).
 *
 * After A. Reshetov, "Morphological Antialiasing" (2009): where a slanted edge steps from one row
 * (or column) to the next, the pixels along the step are blended with those across the edge, by the
 * area a straight line through the steps would cut off them: from a half at the step to nothing in
 * the middle between two steps. Only steps of one pixel count: a longer one is a real corner, or a
 * steep edge whose steps the other direction finds.
 *
 * 1. a bit for each pixel that differs from the one below (below[]), or from the one to its left
 *    (left[]): 128 pixels a vector. For the edges running down the columns that takes the
 *    NUCLEUS_MLAA_REACH rows above and below the band too, which pass through a small ring;
 * 2. the steps, from those bits; each adds to the weights of the pixels along it;
 * 3. the pixels with weights are blended in place, and the band written out.
 * Every band finds the same steps as its neighbours do, so none can be seen. */

#include <stddef.h>
#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <mlaa_params.h>
#include <nucleus_sync.h>

typedef vector unsigned char vb;
typedef vector unsigned short vh;
typedef vector unsigned int vu;

#define INLINE		static inline __attribute__((always_inline))

#define TAG_BAND	8		/* the band's rows, in and out */
#define TAG_RING	9		/* + slot */
#define SLOTS		3
#define DMA_MAX		16384

#define REACH		NUCLEUS_MLAA_REACH
#define BITS		((NUCLEUS_MLAA_WIDTH + 127) / 128)	/* vectors of a row's bits */
#define BROW		(BITS + 1)							/* ... and an empty one between rows */
#define GROUPS		(NUCLEUS_MLAA_WIDTH / 4)			/* of 4 pixels, a row */
#define POOL		2048								/* groups with weights, a band */

/* The weights of pixel k from a step, of an edge with n pixels to its other end: of 256. */
#define W(n, k)		((k) * 2 + 2 <= (n) ? (128 * (n) - 128 * (2 * (k) + 1) + (n) / 2) / (n)			\
					 : (k) * 2 + 1 == (n) ? (32 + (n) / 2) / (n) : 0)
#define W4(n, k)	W(n, k), W(n, k + 1), W(n, k + 2), W(n, k + 3)
#define WN(n)		{ W4(n, 0), W4(n, 4), W4(n, 8), W4(n, 12) }
static const uint8_t weight[REACH][REACH / 2] = {
	WN(1), WN(2), WN(3), WN(4), WN(5), WN(6), WN(7), WN(8), WN(9), WN(10), WN(11),
	WN(12), WN(13), WN(14), WN(15), WN(16), WN(17), WN(18), WN(19), WN(20), WN(21), WN(22),
	WN(23), WN(24), WN(25), WN(26), WN(27), WN(28), WN(29), WN(30), WN(31), WN(32),
};

/* Row i is the picture's row first_row - TOP + i. */
#define TOP			(REACH + 1)
#define BIT_ROWS	(NUCLEUS_MLAA_ROWS + 2 * REACH + 4)
static union { vu v[BIT_ROWS + 1][BROW]; uint32_t w[BIT_ROWS + 1][BROW * 4]; } below_, left_;
#define below		(below_.w + 1)		/* bit x (the first is a word's highest): differs from the pixel below */
#define left		(left_.w + 1)		/* ... from the pixel to the left */

static vb colours[NUCLEUS_MLAA_COLOURS / 16] __attribute__((aligned(128)));
static union {
	struct {
		vb weights[POOL];					/* 4 pixels: from above, below, left and right */
		uint16_t map[NUCLEUS_MLAA_ROWS][GROUPS];	/* each group's place there; 0: none */
	} s;
	vb ring[1];
} work __attribute__((aligned(128)));
static vb luma[2][NUCLEUS_MLAA_WIDTH / 16 + 8];		/* a row's and the last one's */
static uint32_t used, dropped;

INLINE void wait_tags(uint32_t mask)
{
	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
}

static void dma(volatile void *ls, uint64_t ea, uint32_t size, uint32_t tag, int put)
{
	while (size) {
		const uint32_t n = size < DMA_MAX ? size : DMA_MAX;

		if (put)
			mfc_put(ls, ea, n, tag, 0, 0);
		else
			mfc_get(ls, ea, n, tag, 0, 0);
		ls = (volatile char *)ls + n;
		ea += n;
		size -= n;
	}
}

/* the pixels' brightness, (r + 2 g + b) / 4 */
static void luma_row(const vb *p, vb *y, uint32_t vectors)
{
	const vb rg = { 1, 5, 9, 13, 17, 21, 25, 29, 2, 6, 10, 14, 18, 22, 26, 30 };
	const vb bb = { 3, 7, 11, 15, 19, 23, 27, 31, 3, 7, 11, 15, 19, 23, 27, 31 };
	const vb high = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	const vb low = { 8, 9, 10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29, 30, 31 };

#define LUMA(k)																						\
	const vb a##k = p[4 * k], b##k = p[4 * k + 1], c##k = p[4 * k + 2], d##k = p[4 * k + 3];			\
	const vb s##k = spu_shuffle(a##k, b##k, rg), t##k = spu_shuffle(c##k, d##k, rg);					\
	const vb u##k = spu_shuffle(spu_shuffle(a##k, b##k, bb), spu_shuffle(c##k, d##k, bb), high);		\
	const vb y##k = spu_avg(spu_avg(spu_shuffle(s##k, t##k, high), u##k), spu_shuffle(s##k, t##k, low));

	/* up to 3 vectors too many: colours, work and luma have room for them */
	for (uint32_t i = 0; i < vectors; i += 4, p += 16, y += 4) {
		LUMA(0) LUMA(1) LUMA(2) LUMA(3)
		y[0] = y0;
		y[1] = y1;
		y[2] = y2;
		y[3] = y3;
	}
}

/* 8 times 16 bits, each in the first word's low half, to a vector */
INLINE vu join(const vu *g)
{
	const vb two = { 2, 3, 18, 19, 2, 3, 18, 19, 2, 3, 18, 19, 2, 3, 18, 19 };
	const vb four = { 0, 1, 2, 3, 16, 17, 18, 19, 0, 1, 2, 3, 16, 17, 18, 19 };
	const vb eight = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	const vu a = spu_shuffle(g[0], g[1], two), b = spu_shuffle(g[2], g[3], two);
	const vu c = spu_shuffle(g[4], g[5], two), d = spu_shuffle(g[6], g[7], two);

	return spu_shuffle(spu_shuffle(a, b, four), spu_shuffle(c, d, four), eight);
}

/* the bits of the row with the brightness y, up being the row above's (0: none) */
static void edge_row(const vb *y, const vb *up, vu *above, vu *side, uint32_t vectors, uint32_t threshold)
{
	const vb most = spu_splats((unsigned char)(threshold - 1));
	const vb back = { 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30 };
	vb last = spu_splats(spu_extract(y[0], 0));		/* nothing left of the first pixel */

	for (uint32_t i = 0; i < vectors; i += 8) {
		vu a[8], s[8];

		for (uint32_t k = 0; k < 8; k++) {
			const vb v = y[i + k];

			s[k] = (vu)spu_gather(spu_cmpgt(spu_absd(v, spu_shuffle(last, v, back)), most));
			a[k] = (vu)spu_gather(spu_cmpgt(spu_absd(v, up[i + k]), most));
			last = v;
		}
		above[i / 8] = join(a);
		side[i / 8] = join(s);
	}
}

/* adds a step's weight to a pixel; from: 0 above, 1 below, 2 left, 3 right */
INLINE void add(uint32_t row, uint32_t x, uint32_t from, uint32_t w)
{
	uint32_t at = work.s.map[row][x / 4];

	if (__builtin_expect(!at, 0)) {
		if (used == POOL) {
			dropped++;
			return;
		}
		at = work.s.map[row][x / 4] = used++;
		work.s.weights[at] = spu_splats((unsigned char)0);
	}
	((uint8_t *)&work.s.weights[at])[(x & 3) * 4 + from] += w;
}

/* the steps of the edges along the rows, between row y of the band (-1: the one above it) and the
 * next */
static void steps_along(int y, uint32_t rows, uint32_t vectors)
{
	const uint32_t *line = below[y + TOP];
	const vu *b = (const vu *)line;
	const vu *c0 = (const vu *)left[y + TOP - 1], *c1 = (const vu *)left[y + TOP];
	const vu *c2 = (const vu *)left[y + TOP + 1], *c3 = (const vu *)left[y + TOP + 2];

	for (uint32_t i = 0; i < vectors; i++) {
		/* the bits of the pixels to the left */
		const vu before = spu_or(spu_rlmask(b[i], -1),
								 spu_sl(spu_shuffle(b[i - 1], b[i], ((vb){ 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27 })), 31));
		const vu ends = spu_xor(b[i], before);	/* an edge begins or has just ended here */
		const vu up = spu_andc(spu_andc(c1[i], c2[i]), c0[i]);		/* a step up, of one pixel */
		const vu down = spu_andc(spu_andc(c2[i], c1[i]), c3[i]);
		const union { vu v; uint32_t w[4]; } steps = { spu_and(ends, spu_or(up, down)) };

		if (!spu_extract(spu_orx(steps.v), 0))
			continue;
		for (uint32_t k = 0; k < 4; k++) {
			uint32_t left_over = steps.w[k];
			const uint32_t is_up = spu_extract(up, k), at = i * 4 + k;

			while (left_over) {
				const uint32_t s = spu_extract(spu_cntlz(spu_promote(left_over, 0)), 0), bit = 0x80000000u >> s;
				const uint32_t x = at * 32 + s, to_up = is_up & bit;
				const int row = to_up ? y : y + 1;
				uint32_t n, j;

				left_over ^= bit;
				if ((uint32_t)row >= rows)
					continue;
				if (line[at] & bit) {		/* to the right of the step */
					const uint32_t bits = line[at] << s | (s ? line[at + 1] >> (32 - s) : 0);

					n = spu_extract(spu_cntlz(spu_promote(~bits, 0)), 0);
					for (j = 0; 2 * j < n; j++)
						add(row, x + j, to_up ? 1 : 0, weight[n - 1][j]);
				} else {
					const uint32_t bits = ~((s ? line[at] >> (32 - s) : 0) | line[(int)at - 1] << s);

					n = bits ? 31 - spu_extract(spu_cntlz(spu_promote(bits & -bits, 0)), 0) : 32;
					for (j = 0; 2 * j < n; j++)
						add(row, x - 1 - j, to_up ? 1 : 0, weight[n - 1][j]);
				}
			}
		}
	}
}

/* the steps of the edges down the columns that lie between row y - 1 and y, for the edge left of
 * each pixel */
static void steps_down(int y, int rows, uint32_t vectors)
{
	const uint32_t (*edge)[BROW * 4] = (const uint32_t (*)[BROW * 4])left + TOP;	/* by the band's row */
	const vu *now = (const vu *)edge[y], *was = (const vu *)edge[y - 1];
	const vu *cut = (const vu *)below[y + TOP - 1];

	for (uint32_t i = 0; i < vectors; i++) {
		const vb word = { 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27 };
		const vb next = { 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19 };
		const vu ends = spu_xor(now[i], was[i]);
		vu l, carry, up, down;

		if (!spu_extract(spu_orx(ends), 0))
			continue;
		carry = spu_shuffle(cut[i - 1], cut[i], word);
		l = spu_or(spu_rlmask(cut[i], -1), spu_sl(carry, 31));		/* the cut left of the edge */
		/* a step to the left goes one pixel on at most, one to the right likewise */
		up = spu_andc(spu_andc(l, cut[i]), spu_or(spu_rlmask(cut[i], -2), spu_sl(carry, 30)));
		down = spu_andc(spu_andc(cut[i], l),
						spu_or(spu_sl(cut[i], 1), spu_rlmask(spu_shuffle(cut[i], cut[i + 1], next), -31)));
		const union { vu v; uint32_t w[4]; } steps = { spu_and(ends, spu_or(up, down)) };

		if (!spu_extract(spu_orx(steps.v), 0))
			continue;
		for (uint32_t k = 0; k < 4; k++) {
			uint32_t left_over = steps.w[k];
			const uint32_t is_left = spu_extract(up, k), at = i * 4 + k;

			while (left_over) {
				const uint32_t s = spu_extract(spu_cntlz(spu_promote(left_over, 0)), 0), bit = 0x80000000u >> s;
				const uint32_t to_left = is_left & bit;
				const uint32_t x = at * 32 + s - (to_left ? 1 : 0), from = to_left ? 3 : 2;
				const int step = edge[y][at] & bit ? 1 : -1;	/* the edge goes on down, or came from above */
				const int first = step > 0 ? y : y - 1;
				const vu *e = (const vu *)edge[first] + i, only = spu_and(spu_promote(bit, 0), ((vu){ ~0u, 0, 0, 0 }));
				const vu mask = spu_rlqwbyte(only, -4 * (int)k);
				uint32_t n = 0, j;
				int row = first;

				left_over ^= bit;
				/* does it reach the band? */
				if (step > 0 ? first >= rows || first + REACH / 2 <= 0 : first < 0 || first - REACH / 2 >= rows)
					continue;
				do {		/* 8 rows at a time: does each have the bit? */
#define HAS(o)		spu_orx(spu_and(e[step * (o) * BROW], mask))
					const vb pair = { 0, 1, 2, 3, 16, 17, 18, 19, 0, 1, 2, 3, 16, 17, 18, 19 };
					const vb four = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
					const vu a = spu_shuffle(spu_shuffle(HAS(0), HAS(1), pair), spu_shuffle(HAS(2), HAS(3), pair), four);
					const vu b = spu_shuffle(spu_shuffle(HAS(4), HAS(5), pair), spu_shuffle(HAS(6), HAS(7), pair), four);
					const vu ends_a = spu_gather(spu_cmpeq(a, 0u)), ends_b = spu_gather(spu_cmpeq(b, 0u));
					const uint32_t none = spu_extract(spu_or(spu_sl(ends_a, 4), ends_b), 0);

					e += step * 8 * BROW;
					if (none) {
						n += spu_extract(spu_cntlz(spu_promote(none, 0)), 0) - 24;
						break;
					}
					n += 8;
				} while (n < REACH);
				for (j = 0; 2 * j < n; j++, row += step)
					if ((uint32_t)row < (uint32_t)rows)
						add(row, x, from, weight[n - 1][j]);
			}
		}
	}
}

/* four pixels c, blended with those above, below, to the left and to the right by the weights w */
INLINE vb blend(vb c, vb u, vb d, vb l, vb r, vb w)
{
	/* the channels of pixels 0 and 1, or 2 and 3, to halfwords, and their weights */
	const vb p01 = { 128, 0, 128, 1, 128, 2, 128, 3, 128, 4, 128, 5, 128, 6, 128, 7 };
	const vb p23 = { 128, 8, 128, 9, 128, 10, 128, 11, 128, 12, 128, 13, 128, 14, 128, 15 };
	const vb w01 = { 128, 0, 128, 0, 128, 0, 128, 0, 128, 4, 128, 4, 128, 4, 128, 4 };
	const vb w23 = { 128, 8, 128, 8, 128, 8, 128, 8, 128, 12, 128, 12, 128, 12, 128, 12 };
	const vb s01 = { 2, 3, 2, 3, 2, 3, 2, 3, 6, 7, 6, 7, 6, 7, 6, 7 };
	const vb s23 = { 10, 11, 10, 11, 10, 11, 10, 11, 14, 15, 14, 15, 14, 15, 14, 15 };
	const vb pack = { 2, 18, 6, 22, 10, 26, 14, 30, 2, 18, 6, 22, 10, 26, 14, 30 };
	const vb both = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	const vb none = spu_splats((unsigned char)0);
	const vector signed int half = spu_splats(128);
	vu sum = (vu)spu_sumb(w, none);
	const vb over = (vb)spu_cmpgt(sum, spu_splats(256u));	/* more than all of it: halves */

	w = spu_sel(w, spu_and((vb)spu_rlmask((vh)w, -1), 0x7f), over);
	sum = spu_sub(spu_splats(256u), (vu)spu_sumb(w, none));

#define H(v, p)		((vector signed short)spu_shuffle(v, none, p))
#define ONE(p, q, s, odd, even)																	\
	{																							\
		const vector signed short cc = H(c, p), uu = H(u, p), dd = H(d, p), ll = H(l, p), rr = H(r, p);	\
		const vector signed short wc = H((vb)sum, s), wu = H(w, q);									\
		const vector signed short wd = H(spu_slqwbyte(w, 1), q), wl = H(spu_slqwbyte(w, 2), q);		\
		const vector signed short wr = H(spu_slqwbyte(w, 3), q);									\
		odd = spu_madd(rr, wr, spu_madd(ll, wl, spu_madd(dd, wd, spu_madd(uu, wu, spu_madd(cc, wc, half)))));	\
		even = spu_mhhadd(rr, wr, spu_mhhadd(ll, wl, spu_mhhadd(dd, wd, spu_mhhadd(uu, wu, spu_mhhadd(cc, wc, half)))));	\
	}
	vector signed int o0, e0, o1, e1;
	ONE(p01, w01, s01, o0, e0)
	ONE(p23, w23, s23, o1, e1)
	return spu_shuffle(spu_shuffle((vb)e0, (vb)o0, pack), spu_shuffle((vb)e1, (vb)o1, pack), both);
}

/* the band's groups with weights, in place: a row's results go in when the next row is done */
static void blend_band(uint32_t rows, uint32_t groups)
{
	static vb done[2][GROUPS + 1];
	static uint16_t where[2][GROUPS + 1];
	uint32_t count[2] = { 0, 0 };
	const vb left_of = { 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27 };
	const vb right_of = { 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19 };

	for (uint32_t y = 0; y <= rows; y++) {
		const uint32_t b = y & 1;
		vb *row = colours + (y + 1) * groups;
		uint32_t n = 0, i;

		if (y < rows) {
			const vh *map = (const vh *)work.s.map[y];
			uint16_t *list = where[b];

			for (uint32_t g = 0; g < groups; g += 16, map += 2) {
				/* a bit for each group with weights */
				const vb narrow = { 1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31 };
				uint32_t some = spu_extract(spu_gather(spu_shuffle((vb)spu_cmpgt(map[0], 0), (vb)spu_cmpgt(map[1], 0), narrow)), 0);

				while (some) {
					const uint32_t s = spu_extract(spu_cntlz(spu_promote(some, 0)), 0);

					some ^= 0x80000000u >> s;
					list[n++] = g + s - 16;
				}
			}
			/* two at a time: one's steps fill the other's waits (an odd one's twin goes unused) */
			for (i = 0; i < n; i += 2) {
#define GROUP(k)																				\
				const uint32_t i##k = list[i + k];												\
				const vb *q##k = row + i##k, c##k = q##k[0], u##k = q##k[-(int)groups], d##k = q##k[groups];	\
				/* the first and last pixels have no neighbour there, and no weight for it */		\
				const vb l##k = spu_shuffle(q##k[-1], c##k, left_of), r##k = spu_shuffle(c##k, q##k[1], right_of);	\
				const vb w##k = work.s.weights[work.s.map[y][i##k]];
				GROUP(0) GROUP(1)
				done[b][i] = blend(c0, u0, d0, l0, r0, w0);
				done[b][i + 1] = blend(c1, u1, d1, l1, r1, w1);
			}
		}
		count[b] = n;
		if (y) {
			vb *above = row - groups;

			for (i = 0; i < count[b ^ 1]; i++)
				above[where[b ^ 1][i]] = done[b ^ 1][i];
		}
	}
}

/* adds a band to the frame's counters; the bands finished now */
static uint32_t count_band(uint64_t ea, uint32_t ticks)
{
	static volatile NucleusMlaaCounters line;
	uint32_t done;

	do {
		mfc_getllar(&line, ea, 0, 0);
		mfc_read_atomic_status();
		done = line.done + 1;
		line.done = done;
		line.ticks += ticks;
		line.groups += used - 1;
		line.dropped += dropped;
		mfc_putllc(&line, ea, 0, 0);
	} while (mfc_read_atomic_status() & MFC_PUTLLC_STATUS);
	return done;
}

static void smooth_band(const NucleusMlaaParams *p, int first, int rows)
{
	const uint32_t pitch = p->width * 4, vectors = (p->width + 127u) / 128, y16 = p->width / 16;
	const int height = p->height;
	const int from = first - REACH < 0 ? 0 : first - REACH, to = first + rows + REACH > height ? height : first + rows + REACH;
	const int in0 = first ? first - 1 : 0, in1 = first + rows < height ? first + rows + 1 : height;	/* rows in colours */
	const uint32_t slot_rows = sizeof(work) / (SLOTS * pitch);
	const uint32_t slot_size = (slot_rows * pitch + 127) & ~127u;
	uint32_t k, asked = 0, slot = 0;
	int next, r;
	/* the last vector's bits within the picture: past it the brightness is 0, a false edge */
	const uint32_t beyond = vectors * 128 - p->width;
	const vu inside = spu_slqwbytebc(spu_slqw(spu_splats(~0u), beyond & 7), beyond);

	for (k = 0; k < sizeof(below_) / 16; k++) {
		((vu *)&below_)[k] = spu_splats(0u);
		((vu *)&left_)[k] = spu_splats(0u);
	}

	/* the rows above and below pass through the ring, slot_rows at a time */
	dma(colours + (in0 - first + 1) * (int)(pitch / 16), p->src_ea + (uint64_t)in0 * pitch, (in1 - in0) * pitch, TAG_BAND, 0);
#define RUN(a)		((a) < in0 ? (in0 - (a) < (int)slot_rows ? in0 - (a) : (int)slot_rows)				\
					 : (to - (a) < (int)slot_rows ? to - (a) : (int)slot_rows))
	next = from < in0 ? from : in1;
	for (; asked < SLOTS && next < to; asked++) {
		const int n = RUN(next);

		dma(work.ring + asked * slot_size / 16, p->src_ea + (uint64_t)next * pitch, n * pitch, TAG_RING + asked, 0);
		next += n;
		if (next == in0)
			next = in1;
	}
	for (r = from; r < to;) {
		const int in_band = r == in0;
		const int n = in_band ? in1 - in0 : RUN(r);
		const vb *src = in_band ? colours + (in0 - first + 1) * (int)(pitch / 16) : work.ring + slot * slot_size / 16;
		int i;

		wait_tags(1 << (in_band ? TAG_BAND : TAG_RING + slot));
		for (i = 0; i < n; i++, r++, src += pitch / 16) {
			vb *y = luma[r & 1];
			const vb *up = r > from ? luma[(r & 1) ^ 1] : y;
			const uint32_t row = r - first + TOP;

			luma_row(src, y, y16);
			edge_row(y, up, (vu *)below[row - 1], (vu *)left[row], vectors * 8, p->threshold);
			((vu *)left[row])[vectors - 1] = spu_and(((vu *)left[row])[vectors - 1], inside);
		}
		if (!in_band) {
			if (next < to) {
				const int m = RUN(next);

				dma(work.ring + slot * slot_size / 16, p->src_ea + (uint64_t)next * pitch, m * pitch, TAG_RING + slot, 0);
				next += m;
				if (next == in0)
					next = in1;
			}
			slot = slot + 1 == SLOTS ? 0 : slot + 1;
		}
	}

	for (k = 0; k < sizeof(work.s.map) / 16; k++)
		((vu *)work.s.map)[k] = spu_splats(0u);
	used = 1;
	dropped = 0;
	for (r = -1; r < rows; r++)
		steps_along(r, rows, vectors);
	for (r = -REACH / 2 + 1; r < rows + REACH / 2; r++)
		steps_down(r, rows, vectors);
	blend_band(rows, p->width / 4);

	dma(colours + pitch / 16, p->dst_ea + (uint64_t)first * pitch, rows * pitch, TAG_BAND, 1);
	mfc_sync(TAG_BAND);
	wait_tags(1 << TAG_BAND);
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusMlaaParams *p = MARS_JOB_USER_DATA(job);
	const uint32_t wait_start = spu_readch(SPU_RdDec);
	uint32_t start, label, band, timeout = 0;

	if (p->ready_label_ea && !nucleus_wait_label(p->ready_label_ea, p->value, p->max_polls ? p->max_polls : 1000000, &label))
		timeout = 1;
	start = spu_readch(SPU_RdDec);
	nucleus_atomic_add(p->counters_ea + offsetof(NucleusMlaaCounters, wait_ticks), wait_start - start);
	if (timeout)
		nucleus_atomic_add(p->counters_ea + offsetof(NucleusMlaaCounters, timeouts), 1);
	while ((band = nucleus_atomic_add(p->counters_ea + offsetof(NucleusMlaaCounters, next), 1)) < p->bands) {
		const uint32_t first = band * p->rows;
		uint32_t now;

		smooth_band(p, first, p->height - first < p->rows ? p->height - first : p->rows);
		now = spu_readch(SPU_RdDec);
		if (count_band(p->counters_ea, start - now) == p->bands)
			nucleus_write_label(p->done_label_ea, p->value);
		start = now;
	}
	if (timeout)
		marsJobFail(env, 1);
}

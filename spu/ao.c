/* The AO job: ambient occlusion of a band of half-resolution rows (src/light_params.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <light_params.h>
#include <nucleus_sync.h>

#define M			NUCLEUS_AO_MARGIN
#define PAD			NUCLEUS_AO_PAD
#define E			NUCLEUS_AO_BLUR	/* rows the blur reaches above and below */
#define MD			(M + E)			/* depth rows loaded above and below the band */
#define RING		(2 * E + 1)		/* horizontally blurred rows kept for the vertical blur */
#define RPAD		4				/* floats padding each blurred row on both sides (>= E) */
#define SAMPLES		12
#define TAG_IN		8				/* + buffer (0, 1) */
#define TAG_OUT		10				/* + buffer (0, 1) */
#define H_NONE		0x3c00u			/* depth / zFar of 1 (half bits) and more: no surface */
#define FAR			1e6f			/* the depth of no surface (and off screen): too far to occlude */

typedef vector float vf;
typedef vector unsigned int vu;
typedef vector signed int vi;

#define INLINE		static inline __attribute__((always_inline))

/* the samples in the unit disk (a spiral by the golden angle, the radius growing as the square
 * root), turned by 16 angles; a row uses one of 4 (0, 90, 180, 270 degrees: row_pattern[row & 3]),
 * which the vertical blur's 4 rows (5 taps, the outer two at half weight) average out exactly */
static const vf kernel_x[16][3] = {
	{ { 0.2041f, -0.2607f, 0.0399f, 0.3286f }, { -0.6030f, 0.5712f, -0.1911f, -0.3644f }, { 0.7906f, -0.8224f, 0.3965f, 0.2930f } },
	{ { -0.2041f, 0.2607f, -0.0399f, -0.3286f }, { 0.6030f, -0.5712f, 0.1911f, 0.3644f }, { -0.7906f, 0.8224f, -0.3965f, -0.2930f } },
	{ { 0.1443f, -0.3532f, 0.3497f, -0.0707f }, { -0.3510f, 0.6609f, -0.6377f, 0.2384f }, { 0.3549f, -0.8216f, 0.8794f, -0.4533f } },
	{ { -0.1443f, 0.3532f, -0.3497f, 0.0707f }, { 0.3510f, -0.6609f, 0.6377f, -0.2384f }, { -0.3549f, 0.8216f, -0.8794f, 0.4533f } },
	{ { -0.0000f, 0.2388f, -0.4547f, 0.4286f }, { -0.1067f, -0.3634f, 0.7107f, -0.7016f }, { 0.2887f, 0.3395f, -0.8472f, 0.9341f } },
	{ { 0.0000f, -0.2388f, 0.4547f, -0.4286f }, { 0.1067f, 0.3634f, -0.7107f, 0.7016f }, { -0.2887f, -0.3395f, 0.8472f, -0.9341f } },
	{ { 0.1443f, -0.0155f, -0.2933f, 0.5354f }, { -0.5018f, 0.1470f, 0.3675f, -0.7538f }, { 0.7632f, -0.3415f, -0.3187f, 0.8677f } },
	{ { -0.1443f, 0.0155f, 0.2933f, -0.5354f }, { 0.5018f, -0.1470f, -0.3675f, 0.7538f }, { -0.7632f, 0.3415f, 0.3187f, -0.8677f } },
	{ { 0.0781f, -0.3204f, 0.4353f, -0.2702f }, { -0.1322f, 0.5543f, -0.7298f, 0.5087f }, { 0.0358f, -0.6284f, 0.9345f, -0.7509f } },
	{ { -0.0781f, 0.3204f, -0.4353f, 0.2702f }, { 0.1322f, -0.5543f, 0.7298f, -0.5087f }, { -0.0358f, 0.6284f, -0.9345f, 0.7509f } },
	{ { 0.1886f, -0.3322f, 0.2109f, 0.1396f }, { -0.5163f, 0.6668f, -0.4485f, -0.0682f }, { 0.6199f, -0.8898f, 0.6905f, -0.0868f } },
	{ { -0.1886f, 0.3322f, -0.2109f, -0.1396f }, { 0.5163f, -0.6668f, 0.4485f, 0.0682f }, { -0.6199f, 0.8898f, -0.6905f, 0.0868f } },
	{ { 0.1886f, -0.1495f, -0.1371f, 0.4676f }, { -0.5979f, 0.3887f, 0.0955f, -0.6051f }, { 0.8409f, -0.6299f, 0.0421f, 0.6281f } },
	{ { -0.1886f, 0.1495f, 0.1371f, -0.4676f }, { 0.5979f, -0.3887f, -0.0955f, 0.6051f }, { -0.8409f, 0.6299f, -0.0421f, -0.6281f } },
	{ { 0.0781f, 0.1209f, -0.4048f, 0.5217f }, { -0.3293f, -0.1171f, 0.5835f, -0.7876f }, { 0.5693f, -0.0011f, -0.6310f, 0.9751f } },
	{ { -0.0781f, -0.1209f, 0.4048f, -0.5217f }, { 0.3293f, 0.1171f, -0.5835f, 0.7876f }, { -0.5693f, 0.0011f, 0.6310f, -0.9751f } },
};
static const vf kernel_y[16][3] = {
	{ { 0.0000f, 0.2388f, -0.4547f, 0.4286f }, { -0.1067f, -0.3634f, 0.7107f, -0.7016f }, { 0.2887f, 0.3395f, -0.8472f, 0.9341f } },
	{ { 0.0000f, -0.2388f, 0.4547f, -0.4286f }, { 0.1067f, 0.3634f, -0.7107f, 0.7016f }, { -0.2887f, -0.3395f, 0.8472f, -0.9341f } },
	{ { 0.1443f, -0.0155f, -0.2933f, 0.5354f }, { -0.5018f, 0.1470f, 0.3675f, -0.7538f }, { 0.7632f, -0.3415f, -0.3187f, 0.8677f } },
	{ { -0.1443f, 0.0155f, 0.2933f, -0.5354f }, { 0.5018f, -0.1470f, -0.3675f, 0.7538f }, { -0.7632f, 0.3415f, 0.3187f, -0.8677f } },
	{ { -0.2041f, 0.2607f, -0.0399f, -0.3286f }, { 0.6030f, -0.5712f, 0.1911f, 0.3644f }, { -0.7906f, 0.8224f, -0.3965f, -0.2930f } },
	{ { 0.2041f, -0.2607f, 0.0399f, 0.3286f }, { -0.6030f, 0.5712f, -0.1911f, -0.3644f }, { 0.7906f, -0.8224f, 0.3965f, 0.2930f } },
	{ { -0.1443f, 0.3532f, -0.3497f, 0.0707f }, { 0.3510f, -0.6609f, 0.6377f, -0.2384f }, { -0.3549f, 0.8216f, -0.8794f, 0.4533f } },
	{ { 0.1443f, -0.3532f, 0.3497f, -0.0707f }, { -0.3510f, 0.6609f, -0.6377f, 0.2384f }, { 0.3549f, -0.8216f, 0.8794f, -0.4533f } },
	{ { 0.1886f, -0.1495f, -0.1371f, 0.4676f }, { -0.5979f, 0.3887f, 0.0955f, -0.6051f }, { 0.8409f, -0.6299f, 0.0421f, 0.6281f } },
	{ { -0.1886f, 0.1495f, 0.1371f, -0.4676f }, { 0.5979f, -0.3887f, -0.0955f, 0.6051f }, { -0.8409f, 0.6299f, -0.0421f, -0.6281f } },
	{ { 0.0781f, 0.1209f, -0.4048f, 0.5217f }, { -0.3293f, -0.1171f, 0.5835f, -0.7876f }, { 0.5693f, -0.0011f, -0.6310f, 0.9751f } },
	{ { -0.0781f, -0.1209f, 0.4048f, -0.5217f }, { 0.3293f, 0.1171f, -0.5835f, 0.7876f }, { -0.5693f, 0.0011f, 0.6310f, -0.9751f } },
	{ { -0.0781f, 0.3204f, -0.4353f, 0.2702f }, { 0.1322f, -0.5543f, 0.7298f, -0.5087f }, { -0.0358f, 0.6284f, -0.9345f, 0.7509f } },
	{ { 0.0781f, -0.3204f, 0.4353f, -0.2702f }, { -0.1322f, 0.5543f, -0.7298f, 0.5087f }, { 0.0358f, -0.6284f, 0.9345f, -0.7509f } },
	{ { -0.1886f, 0.3322f, -0.2109f, -0.1396f }, { 0.5163f, -0.6668f, 0.4485f, 0.0682f }, { -0.6199f, 0.8898f, -0.6905f, 0.0868f } },
	{ { 0.1886f, -0.3322f, 0.2109f, 0.1396f }, { -0.5163f, 0.6668f, -0.4485f, -0.0682f }, { 0.6199f, -0.8898f, 0.6905f, -0.0868f } },
};

static const uint8_t row_pattern[4] = { 0, 5, 1, 4 };

/* G-buffer texels of 4 half-resolution pixels (the first of each of 4 quadwords, 2 pixels each):
 * the depth halves into the low half of each word ... */
static const vector unsigned char depth_01 = { 0x80, 0x80, 0, 1, 0x80, 0x80, 16, 17, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80 };
static const vector unsigned char depth_23 = { 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0, 1, 0x80, 0x80, 16, 17 };
/* ... the octahedral normal's two halves into a word */
static const vector unsigned char normal_01 = { 2, 3, 4, 5, 18, 19, 20, 21, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80 };
static const vector unsigned char normal_23 = { 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 2, 3, 4, 5, 18, 19, 20, 21 };

static inline void wait_tags(uint32_t mask)
{
	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
}

INLINE vf vmin(vf a, vf b)
{
	return spu_sel(a, b, spu_cmpgt(a, b));
}

INLINE vf vmax(vf a, vf b)
{
	return spu_sel(a, b, spu_cmpgt(b, a));
}

INLINE vf vabs(vf x)
{
	return (vf)spu_and((vu)x, spu_splats(0x7fffffffu));
}

/* +-1 with x's sign */
INLINE vf vsign(vf x)
{
	return (vf)spu_or(spu_and((vu)x, spu_splats(0x80000000u)), (vu)spu_splats(1.0f));
}

INLINE vf rsqrt4(vf x)
{
	const vf y = spu_rsqrte(x);
	return spu_mul(y, spu_nmsub(spu_mul(spu_mul(x, spu_splats(0.5f)), y), y, spu_splats(1.5f)));
}

/* positive halves (low 16 bits of each word, the rest zero) to floats */
INLINE vf positive_half_to_float(vu h)
{
	return (vf)spu_add(spu_sl(h, 13), spu_splats(0x38000000u));
}

/* halves in the high 16 bits of each word (the rest zero) to floats */
INLINE vf high_half_to_float(vu w)
{
	const vu magnitude = spu_add(spu_rlmask(spu_and(w, spu_splats(0x7fff0000u)), -3), spu_splats(0x38000000u));
	return (vf)spu_sel(magnitude, w, spu_splats(0x80000000u));
}

/* 4 floats from any word-aligned LS address */
INLINE vf load4(const float *p)
{
	const uint32_t a = (uint32_t)p;
	const vu *q = (const vu *)(a & ~15u);
	const int off = (int)(a & 15u);
	return (vf)spu_or(spu_slqwbyte(q[0], off), spu_rlmaskqwbyte(q[1], off - 16));
}

/* a G-buffer row (every other pixel of it) into a depth row (view depth, FAR for no surface) and,
 * if normal, the normals' halves */
static void convert_row(const vu *in, vf *depth, vu *normal, uint32_t quads, vf z_far)
{
	uint32_t q;

	for (q = 0; q < quads; q++) {
		const vu *t = in + 4 * q;
		const vu h = spu_or(spu_shuffle(t[0], t[1], depth_01), spu_shuffle(t[2], t[3], depth_23));
		const vu none = spu_cmpgt(h, spu_splats(H_NONE - 1));
		depth[q] = spu_sel(spu_mul(positive_half_to_float(h), z_far), spu_splats(FAR), none);
		if (normal)
			normal[q] = spu_or(spu_shuffle(t[0], t[1], normal_01), spu_shuffle(t[2], t[3], normal_23));
	}
}

static void fill(vf *v, uint32_t count, float value)
{
	uint32_t i;

	for (i = 0; i < count; i++)
		v[i] = spu_splats(value);
}

/* the AO of a row, unblurred, 1 open: r its half-resolution row, depth its depth row (padded),
 * normal its normals */
static __attribute__((noinline)) void shade_row(const NucleusAoParams *p, uint32_t r, const float *depth, const vu *normal, vf *out,
					  uint32_t quads, uint32_t stride)
{
	const float ax = 4.0f / (p->width * p->p00), cx = (1.0f / p->width - 1.0f) / p->p00;
	const float ay = 4.0f / (p->height * p->p11);
	const float ycoef = (1.0f - 1.0f / p->height) / p->p11 - (float)r * ay;
	const float kpx = p->radius * (float)(p->width / 2) * 0.5f * p->p00;
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vf inv_r2 = spu_splats(1.0f / (p->radius * p->radius));
	const vf bias = spu_splats(p->bias), depth_bias = spu_splats(1.0f / 1024.0f);
	const vf scale = spu_splats(p->strength / SAMPLES);
	const vf lane = { 0.0f, 1.0f, 2.0f, 3.0f };
	const vf vycoef = spu_splats(ycoef);
	uint32_t q;

	for (q = 0; q < quads; q++) {
		const vf z = *(const vf *)(depth + PAD + 4 * q);
		const vu none = spu_cmpgt(z, spu_splats(0.5f * FAR));
		const vu *k;
		vf zmin, rpx, nx, ny, nz, ox, oy, inv, xc, X, Y, sum, ao;
		vi index[3];
		vf off_x[3], off_y[3];
		uint32_t s, pattern;

		if (spu_extract(spu_gather(none), 0) == 0xf) {
			out[q] = one;
			continue;
		}
		/* the nearest of the quad's surfaces decides the radius in pixels */
		zmin = spu_sel(z, spu_splats(FAR), none);
		zmin = vmin(zmin, spu_rlqwbyte(zmin, 8));
		zmin = vmin(zmin, spu_rlqwbyte(zmin, 4));
		rpx = spu_mul(spu_splats(kpx), spu_re(zmin));
		rpx = vmin(rpx, spu_splats((float)M));
		if (spu_extract(rpx, 0) < 0.5f) {
			out[q] = one;	/* far: the radius is below a pixel */
			continue;
		}

		/* the octahedral normal */
		k = normal + q;
		ox = high_half_to_float(spu_and(*k, spu_splats(0xffff0000u)));
		oy = high_half_to_float(spu_sl(*k, 16));
		nz = spu_sub(spu_sub(one, vabs(ox)), vabs(oy));
		{
			const vu back = spu_cmpgt(zero, nz);
			nx = spu_sel(ox, spu_mul(spu_sub(one, vabs(oy)), vsign(ox)), back);
			ny = spu_sel(oy, spu_mul(spu_sub(one, vabs(ox)), vsign(oy)), back);
		}
		inv = rsqrt4(spu_madd(nx, nx, spu_madd(ny, ny, spu_mul(nz, nz))));
		nx = spu_mul(nx, inv);
		ny = spu_mul(ny, inv);
		nz = spu_mul(nz, inv);

		/* the pixels' view positions (z: -depth) */
		xc = spu_madd(spu_add(spu_splats((float)(4 * q)), lane), spu_splats(ax), spu_splats(cx));
		X = spu_mul(xc, z);
		Y = spu_mul(vycoef, z);

		/* the samples' pixel offsets, rounded (+ 16.5, truncated, - 16: the margin is below 16);
		 * as offsets into the depth rows, and the rounded offsets in view units at depth 1 */
		pattern = row_pattern[r & 3];
		for (s = 0; s < 3; s++) {
			const vi dx = spu_sub(spu_convts(spu_madd(kernel_x[pattern][s], rpx, spu_splats(16.5f)), 0), spu_splats(16));
			const vi dy = spu_sub(spu_convts(spu_madd(kernel_y[pattern][s], rpx, spu_splats(16.5f)), 0), spu_splats(16));
			index[s] = spu_add(dx, (vi)spu_mulo((vector signed short)dy, (vector signed short)spu_splats((int)stride)));
			off_x[s] = spu_mul(spu_convtf(dx, 0), spu_splats(ax));
			off_y[s] = spu_mul(spu_convtf(dy, 0), spu_splats(ay));
		}

		/* all 12 written out, into 3 sums: independent work for both pipelines */
		{
			const float *zq = depth + PAD + 4 * q;
			const vf vn_bias = spu_mul(depth_bias, z);
			vf sum0 = zero, sum1 = zero, sum2 = zero;
#define SAMPLE(v, k, sum)                                                                                   \
	do {                                                                                                    \
		const vf zs = load4(zq + spu_extract(index[v], k));                                                 \
		const vf xs = spu_mul(spu_add(xc, spu_splats(spu_extract(off_x[v], k))), zs);                       \
		const vf ys = spu_mul(spu_sub(vycoef, spu_splats(spu_extract(off_y[v], k))), zs);                   \
		const vf vx = spu_sub(xs, X), vy = spu_sub(ys, Y), vz = spu_sub(z, zs);                             \
		const vf vn = spu_madd(vx, nx, spu_madd(vy, ny, spu_msub(vz, nz, vn_bias)));                        \
		const vf vv = spu_madd(vx, vx, spu_madd(vy, vy, spu_madd(vz, vz, spu_splats(1e-6f))));              \
		/* above the surface (less the depth's precision), seen from the pixel, near enough */            \
		const vf c = spu_msub(vn, spu_rsqrte(vv), bias);                                                    \
		const vf fade = spu_nmsub(vv, inv_r2, one);                                                         \
		sum = spu_madd(vmax(c, zero), vmax(fade, zero), sum);                                               \
	} while (0)
			SAMPLE(0, 0, sum0);
			SAMPLE(0, 1, sum1);
			SAMPLE(0, 2, sum2);
			SAMPLE(0, 3, sum0);
			SAMPLE(1, 0, sum1);
			SAMPLE(1, 1, sum2);
			SAMPLE(1, 2, sum0);
			SAMPLE(1, 3, sum1);
			SAMPLE(2, 0, sum2);
			SAMPLE(2, 1, sum0);
			SAMPLE(2, 2, sum1);
			SAMPLE(2, 3, sum2);
#undef SAMPLE
			sum = spu_add(spu_add(sum0, sum1), sum2);
		}
		ao = vmax(spu_nmsub(sum, scale, one), zero);
		out[q] = spu_sel(ao, one, none);
	}
}

/* x / y for y >= 1 */
INLINE vf divide(vf x, vf y)
{
	const vf e = spu_re(y);
	return spu_mul(x, spu_madd(spu_nmsub(y, e, spu_splats(1.0f)), e, e));
}

/* a neighbour's weight in the blur: base, less as its depth differs from the centre's (none from
 * 1/8 of it); tol_base: base * 8 / the centre's depth */
INLINE vf blur_weight(vf zt, vf zc, vf tol_base, vf base)
{
	return vmax(spu_nmsub(vabs(spu_sub(zt, zc)), tol_base, base), spu_splats(0.0f));
}

/* the floats 2 and 1 before and 1 and 2 after each of cur's, from the vectors around it */
static const vector unsigned char before_2 = { 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23 };
static const vector unsigned char before_1 = { 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27 };
static const vector unsigned char after_1 = { 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19 };
#define after_2		before_2

/* the horizontal blur of an AO row (ao: RPAD padding of 1s on both sides; depth: its depth row,
 * PAD padding of FAR) into out (RPAD padding); 4 pixels at a time from the aligned vectors
 * around them */
static void blur_row(const float *ao, const float *depth, float *out, uint32_t quads)
{
	const vf *a = (const vf *)ao, *d = (const vf *)depth;
	const vf half = spu_splats(0.5f), one = spu_splats(1.0f), eight = spu_splats(8.0f), four = spu_splats(4.0f);
	vf ap = a[-1], ac = a[0], dp = d[-1], dc = d[0];
	uint32_t q;

	for (q = 0; q < quads; q++) {
		const vf an = a[q + 1], dn = d[q + 1];
		const vf tol = spu_mul(spu_re(dc), eight), tol_half = spu_mul(spu_re(dc), four);
		const vf w0 = blur_weight(spu_shuffle(dp, dc, before_2), dc, tol_half, half);
		const vf w1 = blur_weight(spu_shuffle(dp, dc, before_1), dc, tol, one);
		const vf w3 = blur_weight(spu_shuffle(dc, dn, after_1), dc, tol, one);
		const vf w4 = blur_weight(spu_shuffle(dc, dn, after_2), dc, tol_half, half);
		const vf sum = spu_madd(w0, spu_shuffle(ap, ac, before_2), spu_madd(w1, spu_shuffle(ap, ac, before_1),
							   spu_madd(w3, spu_shuffle(ac, an, after_1), spu_madd(w4, spu_shuffle(ac, an, after_2), ac))));
		const vf weights = spu_add(spu_add(w0, w1), spu_add(spu_add(w3, w4), one));
		((vf *)out)[q] = divide(sum, weights);
		ap = ac;
		ac = an;
		dp = dc;
		dc = dn;
	}
}

/* the vertical blur of 5 horizontally blurred rows (rows[2] the centre), weighted by their depth
 * rows (depth[2] the centre's), packed: 0xff, ao, the lights' (1 - direct * (1 - ao)), ao */
static void blur_column(const float *const rows[RING], const float *const depth[RING], vu *out, uint32_t quads,
						vf direct)
{
	const vf one = spu_splats(1.0f);
	uint32_t q;

	for (q = 0; q < quads; q++) {
		const vf zc = ((const vf *)depth[2])[q];
		const vf re = spu_re(zc), tol = spu_mul(re, spu_splats(8.0f)), tol_half = spu_mul(re, spu_splats(4.0f));
		const vf half = spu_splats(0.5f);
		const vf w0 = blur_weight(((const vf *)depth[0])[q], zc, tol_half, half);
		const vf w1 = blur_weight(((const vf *)depth[1])[q], zc, tol, one);
		const vf w3 = blur_weight(((const vf *)depth[3])[q], zc, tol, one);
		const vf w4 = blur_weight(((const vf *)depth[4])[q], zc, tol_half, half);
		const vf sum = spu_madd(w0, ((const vf *)rows[0])[q], spu_madd(w1, ((const vf *)rows[1])[q],
							   spu_madd(w3, ((const vf *)rows[3])[q], spu_madd(w4, ((const vf *)rows[4])[q],
																			  ((const vf *)rows[2])[q]))));
		const vf weights = spu_add(spu_add(w0, w1), spu_add(spu_add(w3, w4), one));
		const vf ao = spu_sel(divide(sum, weights), one, spu_cmpgt(zc, spu_splats(0.5f * FAR)));
		const vu a = spu_convtu(spu_madd(ao, spu_splats(255.0f), spu_splats(0.5f)), 0);
		const vu l = spu_convtu(spu_madd(spu_nmsub(direct, spu_sub(one, ao), one), spu_splats(255.0f),
										 spu_splats(0.5f)), 0);
		out[q] = spu_or(spu_or(spu_splats(0xff000000u), spu_sl(a, 16)), spu_or(spu_sl(l, 8), a));
	}
}

/* adds the job to the counter line atomically; returns the tiles and AO jobs landed with this one */
static uint32_t count_job(uint64_t ea, uint32_t ticks, uint32_t wait_ticks, uint32_t timeout)
{
	static volatile NucleusLightCounters line;
	uint32_t landed;

	do {
		mfc_getllar(&line, ea, 0, 0);
		mfc_read_atomic_status();
		landed = line.landed + 1;
		line.landed = landed;
#ifdef NUCLEUS_PROFILE
		line.jobs += 1;
		line.ao_jobs += 1;
		line.ao_ticks += ticks;
		line.wait_ticks += wait_ticks;
		line.timeouts += timeout;
#else
		(void)ticks;
		(void)wait_ticks;
		(void)timeout;
#endif
		mfc_putllc(&line, ea, 0, 0);
	} while (mfc_read_atomic_status() & MFC_PUTLLC_STATUS);
	return landed;
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusAoParams *p = MARS_JOB_USER_DATA(job);
	const uint32_t w2 = p->width / 2, h2 = p->height / 2, quads = w2 / 4;
	const uint32_t stride = w2 + 2 * PAD;	/* floats per depth row */
	const uint32_t rstride = w2 + 2 * RPAD;	/* floats per AO row */
	const uint32_t loads = p->rows + 2 * MD;
	const uint32_t max_polls = p->max_polls ? p->max_polls : 1000000;
	const vf z_far = spu_splats(p->z_far), direct = spu_splats(p->direct);
	float *depth = env->scratch;
	vu *normal = (vu *)(depth + loads * stride);
	vu *stage[2], *out[2];
	float *shaded, *ring;
	uint32_t label, wait_start, start, i, timeout = 0;
	int j;

	stage[0] = normal + (p->rows + 2 * E) * quads;
	stage[1] = stage[0] + p->width / 2;	/* width * 8 bytes */
	out[0] = stage[1] + p->width / 2;
	out[1] = out[0] + quads;
	shaded = (float *)(out[1] + quads);
	ring = shaded + rstride;

	/* the GPU has copied the frame's G-buffer: without a label, a barrier has seen to it */
	wait_start = spu_readch(SPU_RdDec);
	if (p->ready_label_ea && !nucleus_wait_label(p->ready_label_ea, p->value, max_polls, &label))
		timeout = 1;
	start = spu_readch(SPU_RdDec);

	/* the band's rows, the blur's and the samples' margins: row i (half resolution first_row - MD
	 * + i) from the G-buffer row twice that; the next one comes in while one is converted. The
	 * normals: the band's rows and the blur's. */
#define ROW_OF(i)	((int)p->first_row - MD + (int)(i))
#define ON_SCREEN(r)	((r) >= 0 && (r) < (int)h2)
	if (ON_SCREEN(ROW_OF(0)))
		mfc_get(stage[0], p->packed_ea + (uint64_t)(2 * ROW_OF(0)) * p->packed_pitch, p->width * 8, TAG_IN, 0, 0);
	for (i = 0; i < loads; i++) {
		const int r = ROW_OF(i);
		vf *row = (vf *)(depth + i * stride);

		if (i + 1 < loads && ON_SCREEN(ROW_OF(i + 1)))
			mfc_get(stage[(i + 1) & 1], p->packed_ea + (uint64_t)(2 * ROW_OF(i + 1)) * p->packed_pitch,
					p->width * 8, TAG_IN + ((i + 1) & 1), 0, 0);
		if (!ON_SCREEN(r)) {
			fill(row, stride / 4, FAR);
			continue;
		}
		fill(row, PAD / 4, FAR);
		fill(row + (PAD + w2) / 4, PAD / 4, FAR);
		wait_tags(1 << (TAG_IN + (i & 1)));
		convert_row(stage[i & 1], row + PAD / 4,
					i >= M && i < M + (uint32_t)p->rows + 2 * E ? normal + (i - M) * quads : 0, quads, z_far);
	}

	/* the AO rows' padding (1s: their depth's FAR padding weighs them out anyway) */
	fill((vf *)shaded, RPAD / 4, 1.0f);
	fill((vf *)(shaded + RPAD + w2), RPAD / 4, 1.0f);

	/* each row from E above the band to E below: shaded, blurred horizontally into the ring; once
	 * the ring holds a band row's 2 E + 1, that row blurred vertically, packed and put */
	for (j = -E; j < (int)p->rows + E; j++) {
		const int r = (int)p->first_row + j;
		const float *d = depth + (j + MD) * stride + PAD;

		if (ON_SCREEN(r))
			shade_row(p, (uint32_t)r, d - PAD, normal + (j + E) * quads, (vf *)(shaded + RPAD), quads, stride);
		else
			fill((vf *)(shaded + RPAD), quads, 1.0f);
		blur_row(shaded + RPAD, d, ring + ((j + E) % RING) * rstride + RPAD, quads);

		if (j >= E) {
			const int o = j - E;	/* the band row the ring now centres on */
			const uint32_t b = o & 1;
			const float *rows[RING], *depths[RING];
			int t;
			for (t = 0; t < RING; t++) {
				rows[t] = ring + ((o + t) % RING) * rstride + RPAD;
				depths[t] = depth + (o + t - E + MD) * stride + PAD;
			}
			wait_tags(1 << (TAG_OUT + b));
			blur_column(rows, depths, out[b], quads, direct);
			mfc_put(out[b], p->ao_ea + (uint64_t)(p->first_row + o) * p->ao_pitch, w2 * 4, TAG_OUT + b, 0, 0);
		}
	}

	/* the rows have landed before they count; the job finishing the frame tells the GPU */
	wait_tags((1 << TAG_OUT) | (1 << (TAG_OUT + 1)));
	mfc_sync(TAG_OUT);
	wait_tags(1 << TAG_OUT);
	if (count_job(p->counters_ea, start - spu_readch(SPU_RdDec), wait_start - start, timeout) == p->total)
		nucleus_write_label(p->done_label_ea, p->value);
	if (timeout)
		marsJobFail(env, NUCLEUS_LIGHT_TIMEOUT);
}

/* The light job: deferred point lights for a run of screen tiles (src/light_params.h). */

#include <stdint.h>

#include <spu_intrinsics.h>
#include <spu_mfcio.h>

#include <mars/job.h>

#include <light_params.h>
#include <nucleus_sync.h>

#define TW			NUCLEUS_LIGHT_TILE_W
#define TH			NUCLEUS_LIGHT_TILE_H
#define TILE_QUADS	(TW * TH / 4)	/* quads (4 pixels) in a tile: a vector out, two in */
#define TAG_IN		8				/* + buffer (0, 1) */
#define TAG_OUT		10				/* + buffer (0, 1) */
#define H_NONE		0x3c00u			/* depth / zFar of 1 (half bits) and more: no surface */

typedef vector float vf;
typedef vector unsigned int vu;
typedef vector signed int vi;

#define INLINE		static inline __attribute__((always_inline))

/* a light, splatted */
typedef struct LightV {
	vf x, y, z, w;	/* position, 1 / range^2 */
	vf r, g, b, a;	/* colour / 2, mean */
} LightV;

/* 4 pixels being lit: what every light needs of them, and their sums */
typedef struct Quad {
	vf px, py, pz;	/* view position */
	vf nx, ny, nz;	/* normal */
	vf vx, vy, vz;	/* towards the eye */
	vf m;			/* shininess */
	vf r, g, b, a;	/* diffuse, specular */
	vu none;		/* no surface */
} Quad;

/* A quad's G-buffer is two vectors, lo (pixels 0, 1) and hi (2, 3), 4 halves a pixel
 * (x depth / zFar, y and z the octahedral normal, w shininess): these gather one half of each
 * pixel into the low half of a word. */
static const vector unsigned char half_x = { 0x80, 0x80, 0, 1, 0x80, 0x80, 8, 9, 0x80, 0x80, 16, 17, 0x80, 0x80, 24, 25 };
static const vector unsigned char half_y = { 0x80, 0x80, 2, 3, 0x80, 0x80, 10, 11, 0x80, 0x80, 18, 19, 0x80, 0x80, 26, 27 };
static const vector unsigned char half_z = { 0x80, 0x80, 4, 5, 0x80, 0x80, 12, 13, 0x80, 0x80, 20, 21, 0x80, 0x80, 28, 29 };
static const vector unsigned char half_w = { 0x80, 0x80, 6, 7, 0x80, 0x80, 14, 15, 0x80, 0x80, 22, 23, 0x80, 0x80, 30, 31 };

static mfc_list_element_t in_list[2][TH] __attribute__((aligned(16)));
static mfc_list_element_t out_list[2][TH] __attribute__((aligned(16)));
static uint16_t tile_list[NUCLEUS_LIGHT_MAX];	/* the lights reaching the tile being lit */
static LightV tile_lights[NUCLEUS_LIGHT_MAX];	/* ... splatted */
static float radius[NUCLEUS_LIGHT_MAX];
/* the job's diagnostics (NucleusLightCounters), kept in NUCLEUS_DEBUG builds only */
static uint32_t tiles_surface, d_min, d_max, culled_depth, culled_side;
#ifdef NUCLEUS_DEBUG
#define STAT(statement) do { statement; } while (0)
#else
#define STAT(statement) do { } while (0)
#endif

static inline void wait_tags(uint32_t mask)
{
	mfc_write_tag_mask(mask);
	mfc_read_tag_status_all();
}

INLINE int any(vu mask)
{
	return spu_extract(spu_gather(mask), 0) != 0;
}

INLINE vf rsqrt4(vf x)
{
	/* the estimate (12 bits) and one Newton step: y * (1.5 - 0.5 * x * y * y) */
	const vf y = spu_rsqrte(x);
	return spu_mul(y, spu_nmsub(spu_mul(spu_mul(x, spu_splats(0.5f)), y), y, spu_splats(1.5f)));
}

/* log2(x), x > 0: exponent + log2(1 + t) of the mantissa as t * P(t) (error about 1e-6) */
INLINE vf log2_4(vf x)
{
	const vu bits = (vu)x;
	const vi e = spu_sub((vi)spu_rlmask(bits, -23), spu_splats(127));
	const vf t = spu_sub((vf)spu_or(spu_and(bits, spu_splats(0x007fffffu)), spu_splats(0x3f800000u)),
						 spu_splats(1.0f));
	vf p = spu_splats(0.02001665f);
	p = spu_madd(p, t, spu_splats(-0.09462681f));
	p = spu_madd(p, t, spu_splats(0.21394321f));
	p = spu_madd(p, t, spu_splats(-0.33837721f));
	p = spu_madd(p, t, spu_splats(0.47749636f));
	p = spu_madd(p, t, spu_splats(-0.72114408f));
	p = spu_madd(p, t, spu_splats(1.44269300f));
	return spu_madd(p, t, spu_convtf(e, 0));
}

/* 2^y for y >= -126 (clamped): 2^floor(y) in the exponent, 2^fraction by P (rel. error 1.2e-7) */
INLINE vf exp2_4(vf y)
{
	vi i;
	vf f, p;

	y = spu_sel(y, spu_splats(-126.0f), spu_cmpgt(spu_splats(-126.0f), y));
	i = spu_convts(y, 0);	/* towards zero */
	i = spu_add(i, (vi)spu_cmpgt(spu_convtf(i, 0), y));	/* floor: -1 where it rounded up */
	f = spu_sub(y, spu_convtf(i, 0));
	p = spu_splats(0.00189375f);
	p = spu_madd(p, f, spu_splats(0.00894959f));
	p = spu_madd(p, f, spu_splats(0.05586034f));
	p = spu_madd(p, f, spu_splats(0.24014182f));
	p = spu_madd(p, f, spu_splats(0.69315451f));
	p = spu_madd(p, f, spu_splats(0.99999988f));
	return (vf)spu_add((vi)p, spu_sl(i, 23));
}

INLINE vf vabs(vf x)
{
	return (vf)spu_and((vu)x, spu_splats(0x7fffffffu));
}

/* +-1 with x's sign (zero counts as positive, -0 as negative) */
INLINE vf vsign(vf x)
{
	return (vf)spu_or(spu_and((vu)x, spu_splats(0x80000000u)), (vu)spu_splats(1.0f));
}

/* halves (low 16 bits of each word) to floats, without infinities or NaNs; zero comes out as
 * 2^-15 (+-3e-5) */
INLINE vf half_to_float(vu h)
{
	return (vf)spu_or(spu_sl(spu_and(h, spu_splats(0x8000u)), 16),
					  spu_add(spu_sl(spu_and(h, spu_splats(0x7fffu)), 13), spu_splats(0x38000000u)));
}

static float half_to_float1(uint32_t h)
{
	return spu_extract(half_to_float(spu_splats(h)), 0);
}

INLINE vu to_byte(vf x, int shift)
{
	x = spu_sel(x, spu_splats(1.0f), spu_cmpgt(x, spu_splats(1.0f)));
	return spu_sl(spu_convtu(spu_madd(x, spu_splats(255.0f), spu_splats(0.5f)), 0), shift);
}

static void tile_rect(const NucleusLightParams *p, uint32_t tile, uint32_t *x0, uint32_t *y0, uint32_t *rows)
{
	const uint32_t ty = tile / p->tiles_x;

	*x0 = (tile - ty * p->tiles_x) * TW;
	*y0 = ty * TH;
	*rows = p->height - *y0 < TH ? p->height - *y0 : TH;
}

/* a tile's rows between main memory and LS, one list element per row; texel bytes a pixel */
static void dma_tile(uint64_t base, uint32_t pitch, uint32_t texel, uint32_t x0, uint32_t y0, uint32_t rows,
					 mfc_list_element_t *list, volatile void *ls, uint32_t tag, int put)
{
	const uint64_t ea = base + (uint64_t)y0 * pitch + x0 * texel;
	uint32_t r;

	for (r = 0; r < rows; r++) {
		list[r].notify = 0;
		list[r].reserved = 0;
		list[r].size = TW * texel;
		list[r].eal = (uint32_t)(ea + (uint64_t)r * pitch);
	}
	if (put)
		mfc_putl(ls, ea, list, rows * sizeof(mfc_list_element_t), tag, 0, 0);
	else
		mfc_getl(ls, ea, list, rows * sizeof(mfc_list_element_t), tag, 0, 0);
}

/* the lights reaching the tile's frustum between its nearest and farthest surface */
static uint32_t cull(const NucleusLightParams *p, const NucleusLight *lights, uint32_t x0, uint32_t y0,
					 uint32_t rows, float near, float far)
{
	const float w = p->width, h = p->height;
	const float xl = 2.0f * x0 / w - 1.0f, xr = 2.0f * (x0 + TW) / w - 1.0f;
	const float yt = 1.0f - 2.0f * y0 / h, yb = 1.0f - 2.0f * (y0 + rows) / h;
	const float p00 = p->p00, p11 = p->p11;
	/* the side planes through the eye, unnormalized: their normals' lengths */
	const vf sq = { p00 * p00 + xl * xl, p00 * p00 + xr * xr, p11 * p11 + yt * yt, p11 * p11 + yb * yb };
	const vf len = spu_mul(sq, rsqrt4(sq));
	const float nl = spu_extract(len, 0), nr = spu_extract(len, 1), nt = spu_extract(len, 2),
				nb = spu_extract(len, 3);
	uint32_t i, n = 0;

	for (i = 0; i < p->light_count; i++) {
		const float x = lights[i].position[0], y = lights[i].position[1], z = lights[i].position[2];
		const float r = radius[i], d = -z;

		if (d + r < near || d - r > far) {
			STAT(culled_depth++);
			continue;
		}
		if (p00 * x + xl * z < -r * nl ||		/* left: ndc x >= xl */
			-p00 * x - xr * z < -r * nr ||		/* right: ndc x <= xr */
			-p11 * y - yt * z < -r * nt ||		/* top: ndc y <= yt */
			p11 * y + yb * z < -r * nb) {		/* bottom: ndc y >= yb */
			STAT(culled_side++);
			continue;
		}
		tile_list[n++] = (uint16_t)i;
	}
	return n;
}

INLINE vu depth_bits(vu lo, vu hi)
{
	return (vu)spu_shuffle(lo, hi, half_x);
}

INLINE vu none_of(vu lo, vu hi)
{
	return spu_cmpgt(depth_bits(lo, hi), spu_splats(H_NONE - 1));
}

/* unpacks 4 pixels: view position (as the GPU reconstructs it), normal, shininess */
INLINE void quad_setup(Quad *q, vu lo, vu hi, vf ndc_x, vf view_y, vf z_far, vf inv_p00)
{
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vu dbits = depth_bits(lo, hi);
	const vf depth = spu_mul(half_to_float(dbits), z_far);
	vf ox, oy, nz, inv;
	vu back;

	q->none = spu_cmpgt(dbits, spu_splats(H_NONE - 1));
	q->px = spu_mul(spu_mul(ndc_x, depth), inv_p00);
	q->py = spu_mul(view_y, depth);
	q->pz = spu_sub(zero, depth);

	/* the octahedral normal */
	ox = half_to_float((vu)spu_shuffle(lo, hi, half_y));
	oy = half_to_float((vu)spu_shuffle(lo, hi, half_z));
	nz = spu_sub(spu_sub(one, vabs(ox)), vabs(oy));
	back = spu_cmpgt(zero, nz);
	q->nx = spu_sel(ox, spu_mul(spu_sub(one, vabs(oy)), vsign(ox)), back);
	q->ny = spu_sel(oy, spu_mul(spu_sub(one, vabs(ox)), vsign(oy)), back);
	inv = rsqrt4(spu_madd(q->nx, q->nx, spu_madd(q->ny, q->ny, spu_mul(nz, nz))));
	q->nx = spu_mul(q->nx, inv);
	q->ny = spu_mul(q->ny, inv);
	q->nz = spu_mul(nz, inv);

	q->m = half_to_float((vu)spu_shuffle(lo, hi, half_w));	/* shininess */

	/* towards the eye */
	inv = rsqrt4(spu_madd(q->px, q->px, spu_madd(q->py, q->py, spu_mul(q->pz, q->pz))));
	q->vx = spu_mul(spu_sub(zero, q->px), inv);
	q->vy = spu_mul(spu_sub(zero, q->py), inv);
	q->vz = spu_mul(spu_sub(zero, q->pz), inv);

	q->r = q->g = q->b = q->a = zero;
}

/* adds one light to 4 pixels: d = light - position, d2 = |d|^2, window = 1 - d2 / range^2 */
INLINE void quad_light(Quad *q, const LightV *l, vf dx, vf dy, vf dz, vf d2, vf window)
{
	const vf zero = spu_splats(0.0f);
	const vf rl = rsqrt4(d2);
	const vf lx = spu_mul(dx, rl), ly = spu_mul(dy, rl), lz = spu_mul(dz, rl);
	const vf hx = spu_add(lx, q->vx), hy = spu_add(ly, q->vy), hz = spu_add(lz, q->vz);
	const vf ndl = spu_madd(q->nx, lx, spu_madd(q->ny, ly, spu_mul(q->nz, lz)));
	const vf ndh = spu_mul(spu_madd(q->nx, hx, spu_madd(q->ny, hy, spu_mul(q->nz, hz))),
						   rsqrt4(spu_madd(hx, hx, spu_madd(hy, hy, spu_mul(hz, hz)))));
	/* lit(): diffuse max(n.l, 0); specular (n.h)^m where n.l and n.h are positive */
	const vu specular = spu_and(spu_cmpgt(ndl, zero), spu_cmpgt(ndh, zero));
	const vf diffuse = spu_sel(zero, ndl, spu_cmpgt(ndl, zero));
	const vf spec = spu_sel(zero, exp2_4(spu_mul(q->m, log2_4(spu_sel(spu_splats(1e-20f), ndh, specular)))),
							specular);
	vf w2;

	window = spu_sel(zero, window, spu_cmpgt(window, zero));
	w2 = spu_mul(window, window);
	q->r = spu_madd(spu_mul(w2, l->r), diffuse, q->r);
	q->g = spu_madd(spu_mul(w2, l->g), diffuse, q->g);
	q->b = spu_madd(spu_mul(w2, l->b), diffuse, q->b);
	q->a = spu_madd(spu_mul(w2, l->a), spec, q->a);
}

INLINE vu quad_out(const Quad *q)
{
	return spu_sel(spu_or(spu_or(to_byte(q->a, 24), to_byte(q->r, 16)), spu_or(to_byte(q->g, 8), to_byte(q->b, 0))),
				   spu_splats(0u), q->none);
}

/* lights one tile from in to out; returns the lights that reached it */
static uint32_t shade_tile(const NucleusLightParams *p, const NucleusLight *lights, uint32_t x0, uint32_t y0,
						   uint32_t rows, const vu *in, vu *out)
{
	const uint32_t quads = rows * (TW / 4);
	vu dmin = spu_splats(0xffffffffu), dmax = spu_splats(0u);
	uint32_t q, lo, hi, n, row, k;

	/* the nearest and farthest surface: positive halves order as their bits do */
	for (q = 0; q < quads; q++) {
		const vu d = depth_bits(in[2 * q], in[2 * q + 1]);
		const vu none = spu_cmpgt(d, spu_splats(H_NONE - 1));
		const vu dlo = spu_sel(d, spu_splats(0xffffffffu), none);
		const vu dhi = spu_sel(d, spu_splats(0u), none);
		dmin = spu_sel(dmin, dlo, spu_cmpgt(dmin, dlo));
		dmax = spu_sel(dmax, dhi, spu_cmpgt(dhi, dmax));
	}
	lo = spu_extract(dmin, 0);
	hi = spu_extract(dmax, 0);
	for (k = 1; k < 4; k++) {
		const uint32_t a = spu_extract(dmin, k), b = spu_extract(dmax, k);
		lo = a < lo ? a : lo;
		hi = b > hi ? b : hi;
	}

	if (lo != 0xffffffffu)
		STAT(tiles_surface++; d_min = lo < d_min ? lo : d_min; d_max = hi > d_max ? hi : d_max);
	n = lo == 0xffffffffu ? 0 : cull(p, lights, x0, y0, rows, half_to_float1(lo) * p->z_far,
									 half_to_float1(hi) * p->z_far);
	if (!n) {
		for (q = 0; q < quads; q++)
			out[q] = spu_splats(0u);
		return 0;
	}

	/* the tile's lights as vectors: no scalar loads in the pixel loop */
	for (k = 0; k < n; k++) {
		const NucleusLight *l = &lights[tile_list[k]];
		LightV *v = &tile_lights[k];
		v->x = spu_splats(l->position[0]);
		v->y = spu_splats(l->position[1]);
		v->z = spu_splats(l->position[2]);
		v->w = spu_splats(l->position[3]);
		v->r = spu_splats(l->color[0]);
		v->g = spu_splats(l->color[1]);
		v->b = spu_splats(l->color[2]);
		v->a = spu_splats(l->color[3]);
	}

	{
		const vf lane = { 0.5f, 1.5f, 2.5f, 3.5f };
		const vf ndc_scale = spu_splats(2.0f / p->width);
		const vf inv_p00 = spu_splats(1.0f / p->p00);
		const vf z_far = spu_splats(p->z_far);
		const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);

		for (row = 0; row < rows; row++) {
			const float ndc_y = 1.0f - 2.0f * (y0 + row + 0.5f) / p->height;
			const vf view_y = spu_splats(ndc_y / p->p11);
			const vu *src = in + row * (TW / 2);	/* 8 bytes a pixel */
			vu *dst = out + row * (TW / 4);
			uint32_t xq;

			/* 8 pixels at a time: two independent quads keep the pipelines busy */
			for (xq = 0; xq < TW / 4; xq += 2) {
				Quad a, b;

				const vu *s = src + 2 * xq;

				if (spu_extract(spu_gather(spu_and(none_of(s[0], s[1]), none_of(s[2], s[3]))), 0) == 15) {
					dst[xq] = dst[xq + 1] = spu_splats(0u);
					continue;
				}
				quad_setup(&a, s[0], s[1], spu_madd(spu_add(spu_splats((float)(x0 + xq * 4)), lane), ndc_scale,
													spu_splats(-1.0f)), view_y, z_far, inv_p00);
				quad_setup(&b, s[2], s[3], spu_madd(spu_add(spu_splats((float)(x0 + xq * 4 + 4)), lane), ndc_scale,
													spu_splats(-1.0f)), view_y, z_far, inv_p00);

				for (k = 0; k < n; k++) {
					const LightV *l = &tile_lights[k];
					const vf dxa = spu_sub(l->x, a.px), dya = spu_sub(l->y, a.py), dza = spu_sub(l->z, a.pz);
					const vf dxb = spu_sub(l->x, b.px), dyb = spu_sub(l->y, b.py), dzb = spu_sub(l->z, b.pz);
					const vf d2a = spu_madd(dxa, dxa, spu_madd(dya, dya, spu_mul(dza, dza)));
					const vf d2b = spu_madd(dxb, dxb, spu_madd(dyb, dyb, spu_mul(dzb, dzb)));
					const vf wa = spu_nmsub(d2a, l->w, one), wb = spu_nmsub(d2b, l->w, one);

					if (!any(spu_or(spu_cmpgt(wa, zero), spu_cmpgt(wb, zero))))
						continue;
					quad_light(&a, l, dxa, dya, dza, d2a, wa);
					quad_light(&b, l, dxb, dyb, dzb, d2b, wb);
				}
				dst[xq] = quad_out(&a);
				dst[xq + 1] = quad_out(&b);
			}
		}
	}
	return n;
}

/* adds the job's numbers to the counter line atomically (without NUCLEUS_DEBUG only the job
 * count, which tells the last job); returns the jobs finished with this one */
static uint32_t count_job(uint64_t ea, uint32_t tiles_lit, uint32_t tile_lights, uint32_t ticks, uint32_t polls,
						  uint32_t timeout)
{
	static volatile NucleusLightCounters line;
	uint32_t jobs;

	do {
		mfc_getllar(&line, ea, 0, 0);
		mfc_read_atomic_status();
		jobs = line.jobs + 1;
		line.jobs = jobs;
#ifdef NUCLEUS_DEBUG
		line.tiles_lit += tiles_lit;
		line.tile_lights += tile_lights;
		line.spu_ticks += ticks;
		line.wait_polls += polls;
		line.timeouts += timeout;
		line.tiles_surface += tiles_surface;
		if (tiles_surface) {
			line.d_min = line.d_min == 0 || d_min + 1 < line.d_min ? d_min + 1 : line.d_min;	/* + 1: 0 is unset */
			line.d_max = d_max > line.d_max ? d_max : line.d_max;
		}
		line.culled_depth += culled_depth;
		line.culled_side += culled_side;
#else
		(void)tiles_lit;
		(void)tile_lights;
		(void)ticks;
		(void)polls;
		(void)timeout;
#endif
		mfc_putllc(&line, ea, 0, 0);
	} while (mfc_read_atomic_status() & MFC_PUTLLC_STATUS);
	return jobs;
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusLightParams *p = MARS_JOB_USER_DATA(job);
	const NucleusLight *lights = env->in;
	vu *scratch = env->scratch;
	vu *in[2] = { scratch, scratch + 2 * TILE_QUADS };
	vu *out[2] = { scratch + 4 * TILE_QUADS, scratch + 5 * TILE_QUADS };
	const uint32_t max_polls = p->max_polls ? p->max_polls : 1000000;
	uint32_t polls, label, start, i, x0 = 0, y0 = 0, rows = 0, nx0 = 0, ny0 = 0, nrows = 0;
	uint32_t tiles_lit = 0, tile_lights = 0, timeout = 0;

	/* the GPU has copied the frame's G-buffer */
	polls = nucleus_wait_label(p->ready_label_ea, p->value, max_polls, &label);
	if (!polls) {
		polls = max_polls;
		timeout = 1;
	}
	start = spu_readch(SPU_RdDec);
	tiles_surface = culled_depth = culled_side = d_max = 0;
	d_min = 0xffffffffu;

	for (i = 0; i < p->light_count; i += 4) {
		const vf w = { lights[i].position[3], lights[i + 1 < p->light_count ? i + 1 : i].position[3],
					   lights[i + 2 < p->light_count ? i + 2 : i].position[3],
					   lights[i + 3 < p->light_count ? i + 3 : i].position[3] };
		const vf r = rsqrt4(w);
		uint32_t k;
		for (k = 0; k < 4 && i + k < p->light_count; k++)
			radius[i + k] = spu_extract(r, k);
	}

	/* tile i lit in buffer i & 1 while tile i + 1 comes in; its output goes out meanwhile */
	if (p->tile_count) {
		tile_rect(p, p->first_tile, &x0, &y0, &rows);
		dma_tile(p->packed_ea, p->packed_pitch, 8, x0, y0, rows, in_list[0], in[0], TAG_IN, 0);
	}
	for (i = 0; i < p->tile_count; i++) {
		const uint32_t b = i & 1;
		uint32_t n;

		if (i + 1 < p->tile_count) {
			tile_rect(p, p->first_tile + i + 1, &nx0, &ny0, &nrows);
			dma_tile(p->packed_ea, p->packed_pitch, 8, nx0, ny0, nrows, in_list[b ^ 1], in[b ^ 1], TAG_IN + (b ^ 1), 0);
		}
		wait_tags((1 << (TAG_IN + b)) | (1 << (TAG_OUT + b)));
		n = shade_tile(p, lights, x0, y0, rows, in[b], out[b]);
		if (n)
			STAT(tiles_lit++; tile_lights += n);
		dma_tile(p->light_ea, p->pitch, 4, x0, y0, rows, out_list[b], out[b], TAG_OUT + b, 1);
		x0 = nx0;
		y0 = ny0;
		rows = nrows;
	}

	/* the tiles have landed before they count; the job finishing the frame tells the GPU */
	wait_tags((1 << TAG_OUT) | (1 << (TAG_OUT + 1)));
	mfc_sync(TAG_OUT);
	wait_tags(1 << TAG_OUT);
	if (count_job(p->counters_ea, tiles_lit, tile_lights, start - spu_readch(SPU_RdDec), polls, timeout) == p->jobs)
		nucleus_write_label(p->done_label_ea, p->value);
	if (timeout)
		marsJobFail(env, NUCLEUS_LIGHT_TIMEOUT);
}

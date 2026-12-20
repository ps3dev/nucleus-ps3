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

/* 4 pixels being lit: what every light needs of them */
typedef struct Quad {
	vf px, py, pz;	/* view position */
	vf nx, ny, nz;	/* normal */
	vf vx, vy, vz;	/* towards the eye */
	vf ndv;			/* n . v */
	vf m;			/* shininess */
} Quad;

/* ... and the light summed on them */
typedef struct Sum {
	vf r, g, b, a;	/* diffuse, specular */
} Sum;

#define ROW_QUADS	(TW / 4)
#define GROUP		4				/* quads lit together: independent work for the pipelines */

/* A quad's G-buffer is two vectors, lo (pixels 0, 1) and hi (2, 3), 4 halves a pixel
 * (x depth / zFar, y and z the octahedral normal, w shininess): these gather one half of each
 * pixel into the low half of a word (depth, shininess: positive) ... */
static const vector unsigned char half_x = { 0x80, 0x80, 0, 1, 0x80, 0x80, 8, 9, 0x80, 0x80, 16, 17, 0x80, 0x80, 24, 25 };
static const vector unsigned char half_w = { 0x80, 0x80, 6, 7, 0x80, 0x80, 14, 15, 0x80, 0x80, 22, 23, 0x80, 0x80, 30, 31 };
/* ... or into its high half (the signed normal components) */
static const vector unsigned char high_y = { 2, 3, 0x80, 0x80, 10, 11, 0x80, 0x80, 18, 19, 0x80, 0x80, 26, 27, 0x80, 0x80 };
static const vector unsigned char high_z = { 4, 5, 0x80, 0x80, 12, 13, 0x80, 0x80, 20, 21, 0x80, 0x80, 28, 29, 0x80, 0x80 };

static mfc_list_element_t in_list[2][TH] __attribute__((aligned(16)));
static mfc_list_element_t out_list[2][TH] __attribute__((aligned(16)));
static uint16_t tile_list[NUCLEUS_LIGHT_MAX];	/* the lights reaching the tile being lit */
static LightV tile_lights[NUCLEUS_LIGHT_MAX];	/* ... splatted */
static float radius[NUCLEUS_LIGHT_MAX];
/* the part of the tile each of its lights reaches: rows r0..r1, quad columns q0..q1 */
static uint8_t light_r0[NUCLEUS_LIGHT_MAX], light_r1[NUCLEUS_LIGHT_MAX];
static uint8_t light_q0[NUCLEUS_LIGHT_MAX], light_q1[NUCLEUS_LIGHT_MAX];
static uint16_t row_list[NUCLEUS_LIGHT_MAX];	/* the lights reaching the row being lit */
static Quad row_quads[ROW_QUADS];
static Sum row_sums[ROW_QUADS];
static vu row_none[ROW_QUADS];
/* the tile's quad column edges (ndc x) and row edges (ndc y), and 1 / |their plane's normal| */
static union { vf v[(ROW_QUADS + 1 + 3) / 4]; float f[ROW_QUADS + 4]; } col_edge, col_inv;
static union { vf v[(TH + 1 + 3) / 4]; float f[TH + 4]; } row_edge, row_inv;
/* the job's diagnostics (NucleusLightCounters), kept in NUCLEUS_DEBUG builds only */
static uint32_t tiles_surface, d_min, d_max, culled_depth, culled_side, setup_ticks, shade_ticks, quad_setups,
	quad_lights, row_ticks;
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

/* 2^(b - 127) for b = y + 127, clamped to y >= -126: b's integer part goes into the exponent,
 * 2^fraction by P (rel. error 1e-4: the light buffer has 8 bits). Positive b truncates to its
 * floor, so the bias saves the floor's fix-up. */
INLINE vf exp2_biased(vf b)
{
	vu i;
	vf f, p;

	b = spu_sel(b, spu_splats(1.0f), spu_cmpgt(spu_splats(1.0f), b));
	i = spu_convtu(b, 0);
	f = spu_sub(b, spu_convtf(i, 0));
	p = spu_splats(0.07896726f);
	p = spu_madd(p, f, spu_splats(0.22469316f));
	p = spu_madd(p, f, spu_splats(0.69632477f));
	p = spu_madd(p, f, spu_splats(0.99990029f));
	/* p's exponent (127, or 128 near f = 1) plus i - 127 */
	return (vf)spu_add(spu_add((vu)p, spu_sl(i, 23)), spu_splats((unsigned int)-0x3f800000));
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

/* positive halves (low 16 bits of each word, the rest zero) to floats, as half_to_float */
INLINE vf positive_half_to_float(vu h)
{
	return (vf)spu_add(spu_sl(h, 13), spu_splats(0x38000000u));
}

/* halves in the high 16 bits of each word (the rest zero) to floats, as half_to_float */
INLINE vf high_half_to_float(vu w)
{
	const vu magnitude = spu_add(spu_rlmask(spu_and(w, spu_splats(0x7fff0000u)), -3), spu_splats(0x38000000u));
	return (vf)spu_sel(magnitude, w, spu_splats(0x80000000u));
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

/* unpacks 4 pixels: view position (as the GPU reconstructs it), normal, direction to the eye,
 * shininess; returns where there is no surface */
INLINE vu quad_setup(Quad *q, vu lo, vu hi, vf ndc_x, vf view_y, vf z_far, vf inv_p00)
{
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vu dbits = depth_bits(lo, hi);
	const vf depth = spu_mul(positive_half_to_float(dbits), z_far);
	const vf px = spu_mul(spu_mul(ndc_x, depth), inv_p00), py = spu_mul(view_y, depth), pz = spu_sub(zero, depth);
	vf ox, oy, nx, ny, nz, inv, vx, vy, vz;
	vu back;

	/* the octahedral normal */
	ox = high_half_to_float((vu)spu_shuffle(lo, hi, high_y));
	oy = high_half_to_float((vu)spu_shuffle(lo, hi, high_z));
	nz = spu_sub(spu_sub(one, vabs(ox)), vabs(oy));
	back = spu_cmpgt(zero, nz);
	nx = spu_sel(ox, spu_mul(spu_sub(one, vabs(oy)), vsign(ox)), back);
	ny = spu_sel(oy, spu_mul(spu_sub(one, vabs(ox)), vsign(oy)), back);
	inv = rsqrt4(spu_madd(nx, nx, spu_madd(ny, ny, spu_mul(nz, nz))));
	nx = spu_mul(nx, inv);
	ny = spu_mul(ny, inv);
	nz = spu_mul(nz, inv);

	/* towards the eye */
	inv = spu_sub(zero, rsqrt4(spu_madd(px, px, spu_madd(py, py, spu_mul(pz, pz)))));
	vx = spu_mul(px, inv);
	vy = spu_mul(py, inv);
	vz = spu_mul(pz, inv);

	q->px = px;
	q->py = py;
	q->pz = pz;
	q->nx = nx;
	q->ny = ny;
	q->nz = nz;
	q->vx = vx;
	q->vy = vy;
	q->vz = vz;
	q->ndv = spu_madd(nx, vx, spu_madd(ny, vy, spu_mul(nz, vz)));
	q->m = positive_half_to_float((vu)spu_shuffle(lo, hi, half_w));	/* shininess */
	return spu_cmpgt(dbits, spu_splats(H_NONE - 1));
}

/* the vector from 4 pixels to a light, its length squared, and the light's window there:
 * 1 - |d|^2 / range^2 */
typedef struct ToLight {
	vf dx, dy, dz, d2, window;
} ToLight;

INLINE void to_light(ToLight *t, const Quad *q, const LightV *l)
{
	t->dx = spu_sub(l->x, q->px);
	t->dy = spu_sub(l->y, q->py);
	t->dz = spu_sub(l->z, q->pz);
	t->d2 = spu_madd(t->dx, t->dx, spu_madd(t->dy, t->dy, spu_mul(t->dz, t->dz)));
	t->window = spu_nmsub(t->d2, l->w, spu_splats(1.0f));
}

/* adds one light to 4 pixels. With d = light - position and l = d / |d|: n.h = (n.l + n.v) /
 * |l + v|, where |l + v|^2 = 2 + 2 l.v */
INLINE void quad_light(const Quad *q, Sum *s, const LightV *l, const ToLight *t)
{
	const vf zero = spu_splats(0.0f), two = spu_splats(2.0f), tiny = spu_splats(1e-20f);
	const vf dx = t->dx, dy = t->dy, dz = t->dz, d2 = t->d2, window = t->window;
	const vf rl = rsqrt4(d2);
	const vf ndl = spu_mul(spu_madd(q->nx, dx, spu_madd(q->ny, dy, spu_mul(q->nz, dz))), rl);
	const vf ldv = spu_mul(spu_madd(q->vx, dx, spu_madd(q->vy, dy, spu_mul(q->vz, dz))), rl);
	vf h2 = spu_madd(ldv, two, two), ndh, w2, spec;
	vu lit;

	h2 = spu_sel(h2, tiny, spu_cmpgt(tiny, h2));
	ndh = spu_mul(spu_add(ndl, q->ndv), rsqrt4(h2));
	/* lit(): diffuse max(n.l, 0); specular (n.h)^m where n.l and n.h are positive (where n.h is
	 * not, tiny^m underflows to 0) */
	lit = spu_cmpgt(ndl, zero);
	ndh = spu_sel(tiny, ndh, spu_cmpgt(ndh, tiny));
	spec = (vf)spu_and((vu)exp2_biased(spu_madd(q->m, log2_4(ndh), spu_splats(127.0f))), lit);
	w2 = (vf)spu_and((vu)spu_mul(window, window), spu_cmpgt(window, zero));
	{
		const vf wd = spu_mul(w2, (vf)spu_and((vu)ndl, lit));
		s->r = spu_madd(wd, l->r, s->r);
		s->g = spu_madd(wd, l->g, s->g);
		s->b = spu_madd(wd, l->b, s->b);
		s->a = spu_madd(spu_mul(w2, spec), l->a, s->a);
	}
}

INLINE vu quad_out(const Sum *s, vu none)
{
	return spu_sel(spu_or(spu_or(to_byte(s->a, 24), to_byte(s->r, 16)), spu_or(to_byte(s->g, 8), to_byte(s->b, 0))),
				   spu_splats(0u), none);
}

/* the tile's quad column and row edges as planes through the eye (see cull) */
static void tile_edges(const NucleusLightParams *p, uint32_t x0, uint32_t y0, uint32_t rows)
{
	const float sx = 2.0f / p->width, sy = 2.0f / p->height;
	const vf p00 = spu_splats(p->p00 * p->p00), p11 = spu_splats(p->p11 * p->p11);
	uint32_t i;

	for (i = 0; i <= ROW_QUADS; i++)
		col_edge.f[i] = (float)(x0 + 4 * i) * sx - 1.0f;
	for (i = 0; i <= rows; i++)
		row_edge.f[i] = 1.0f - (float)(y0 + i) * sy;
	for (i = 0; i < sizeof(col_edge.v) / sizeof(vf); i++)
		col_inv.v[i] = rsqrt4(spu_madd(col_edge.v[i], col_edge.v[i], p00));
	for (i = 0; i < sizeof(row_edge.v) / sizeof(vf); i++)
		row_inv.v[i] = rsqrt4(spu_madd(row_edge.v[i], row_edge.v[i], p11));
}

/* the rows and quad columns light k (light i of the frame) reaches, from the signed distances of
 * its centre to their edge planes; false when it reaches none */
static int light_range(const NucleusLightParams *p, const NucleusLight *l, uint32_t k, uint32_t i, uint32_t rows)
{
	union { vf v[(TH + 1 + 3) / 4]; float f[TH + 4]; } dist;
	const vf x = spu_splats(l->position[0] * p->p00), y = spu_splats(l->position[1] * p->p11);
	const vf z = spu_splats(l->position[2]);
	const float r = radius[i];
	uint32_t j, lo = 255, hi = 0;

	/* columns: left edge ndc x >= e (s >= -r), right edge ndc x <= e (s <= r) */
	for (j = 0; j < sizeof(col_edge.v) / sizeof(vf); j++)
		dist.v[j] = spu_mul(spu_madd(col_edge.v[j], z, x), col_inv.v[j]);
	for (j = 0; j < ROW_QUADS; j++) {
		if (dist.f[j] >= -r && dist.f[j + 1] <= r) {
			lo = j < lo ? j : lo;
			hi = j;
		}
	}
	if (lo > hi)
		return 0;
	light_q0[k] = (uint8_t)lo;
	light_q1[k] = (uint8_t)hi;

	/* rows: top edge ndc y <= e (t <= r), bottom edge ndc y >= e (t >= -r) */
	lo = 255;
	hi = 0;
	for (j = 0; j < sizeof(row_edge.v) / sizeof(vf); j++)
		dist.v[j] = spu_mul(spu_madd(row_edge.v[j], z, y), row_inv.v[j]);
	for (j = 0; j < rows; j++) {
		if (dist.f[j] <= r && dist.f[j + 1] >= -r) {
			lo = j < lo ? j : lo;
			hi = j;
		}
	}
	if (lo > hi)
		return 0;
	light_r0[k] = (uint8_t)lo;
	light_r1[k] = (uint8_t)hi;
	return 1;
}

/* lights one tile from in to out; returns the lights that reached it */
static uint32_t shade_tile(const NucleusLightParams *p, const NucleusLight *lights, uint32_t x0, uint32_t y0,
						   uint32_t rows, const vu *in, vu *out)
{
	const uint32_t quads = rows * ROW_QUADS;
	vu dmin = spu_splats(0xffffffffu), dmax = spu_splats(0u);
	uint32_t q, lo, hi, n, row, k, kept;
#ifdef NUCLEUS_DEBUG
	const uint32_t t0 = spu_readch(SPU_RdDec);
	uint32_t t1;
#endif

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

	/* the tile's lights as vectors (no scalar loads in the pixel loop), with the part they reach */
	kept = 0;
	if (n) {
		tile_edges(p, x0, y0, rows);
		for (k = 0; k < n; k++) {
			const NucleusLight *l = &lights[tile_list[k]];
			LightV *v = &tile_lights[kept];
			if (!light_range(p, l, kept, tile_list[k], rows))
				continue;
			v->x = spu_splats(l->position[0]);
			v->y = spu_splats(l->position[1]);
			v->z = spu_splats(l->position[2]);
			v->w = spu_splats(l->position[3]);
			v->r = spu_splats(l->color[0]);
			v->g = spu_splats(l->color[1]);
			v->b = spu_splats(l->color[2]);
			v->a = spu_splats(l->color[3]);
			kept++;
		}
	}
	if (!kept) {
		for (q = 0; q < quads; q++)
			out[q] = spu_splats(0u);
		STAT(setup_ticks += t0 - spu_readch(SPU_RdDec));
		return 0;
	}
#ifdef NUCLEUS_DEBUG
	t1 = spu_readch(SPU_RdDec);
	setup_ticks += t0 - t1;
#endif

	{
		const vf lane = { 0.5f, 1.5f, 2.5f, 3.5f };
		const vf ndc_scale = spu_splats(2.0f / p->width);
		const vf inv_p00 = spu_splats(1.0f / p->p00);
		const vf z_far = spu_splats(p->z_far);
		const vf zero = spu_splats(0.0f);

		for (row = 0; row < rows; row++) {
			const vu *src = in + row * (TW / 2);	/* 8 bytes a pixel */
			vu *dst = out + row * ROW_QUADS;
			uint32_t m = 0, g0 = ROW_QUADS, g1 = 0;

			/* the lights reaching the row, and the quad columns they span, in whole groups */
			for (k = 0; k < kept; k++) {
				if (light_r0[k] <= row && row <= light_r1[k]) {
					row_list[m++] = (uint16_t)k;
					g0 = light_q0[k] < g0 ? light_q0[k] : g0;
					g1 = light_q1[k] > g1 ? light_q1[k] : g1;
				}
			}
			if (!m) {
				for (q = 0; q < ROW_QUADS; q++)
					dst[q] = spu_splats(0u);
				continue;
			}
			g0 &= ~(GROUP - 1);
			g1 = (g1 | (GROUP - 1)) + 1;
			STAT(quad_setups += g1 - g0);

			{
#ifdef NUCLEUS_DEBUG
				const uint32_t r0 = spu_readch(SPU_RdDec);
#endif
				const float ndc_y = 1.0f - 2.0f * (y0 + row + 0.5f) / p->height;
				const vf view_y = spu_splats(ndc_y / p->p11);
				const vf step = spu_mul(spu_splats(4.0f), ndc_scale);
				vf ndc_x = spu_madd(spu_add(spu_splats((float)(x0 + g0 * 4)), lane), ndc_scale, spu_splats(-1.0f));
				/* GROUP quads at a time (g0, g1 are whole groups), written out: independent chains */
				for (q = g0; q < g1; q += GROUP) {
					const vu *s = src + 2 * q;
					uint32_t j;
					row_none[q] = quad_setup(&row_quads[q], s[0], s[1], ndc_x, view_y, z_far, inv_p00);
					row_none[q + 1] = quad_setup(&row_quads[q + 1], s[2], s[3], spu_add(ndc_x, step), view_y, z_far,
												 inv_p00);
					row_none[q + 2] = quad_setup(&row_quads[q + 2], s[4], s[5], spu_madd(spu_splats(2.0f), step, ndc_x),
												 view_y, z_far, inv_p00);
					row_none[q + 3] = quad_setup(&row_quads[q + 3], s[6], s[7], spu_madd(spu_splats(3.0f), step, ndc_x),
												 view_y, z_far, inv_p00);
					for (j = 0; j < GROUP; j++)
						row_sums[q + j].r = row_sums[q + j].g = row_sums[q + j].b = row_sums[q + j].a = zero;
					ndc_x = spu_madd(spu_splats((float)GROUP), step, ndc_x);
				}
				STAT(row_ticks += r0 - spu_readch(SPU_RdDec));
			}

			/* each light over its quads, GROUP quads at a time: independent chains for the
			 * pipelines; a group without a pixel in the light's range is skipped (the sphere's box
			 * ignores depth) */
			for (k = 0; k < m; k++) {
				const uint32_t li = row_list[k];
				const LightV *l = &tile_lights[li];
				const uint32_t end = light_q1[li];
				uint32_t g;
				for (g = light_q0[li] & ~(GROUP - 1); g <= end; g += GROUP) {
					const vf zero = spu_splats(0.0f);
					ToLight t[GROUP];
					to_light(&t[0], &row_quads[g], l);
					to_light(&t[1], &row_quads[g + 1], l);
					to_light(&t[2], &row_quads[g + 2], l);
					to_light(&t[3], &row_quads[g + 3], l);
					if (!any(spu_or(spu_or(spu_cmpgt(t[0].window, zero), spu_cmpgt(t[1].window, zero)),
									spu_or(spu_cmpgt(t[2].window, zero), spu_cmpgt(t[3].window, zero)))))
						continue;
					STAT(quad_lights += GROUP);
					quad_light(&row_quads[g], &row_sums[g], l, &t[0]);
					quad_light(&row_quads[g + 1], &row_sums[g + 1], l, &t[1]);
					quad_light(&row_quads[g + 2], &row_sums[g + 2], l, &t[2]);
					quad_light(&row_quads[g + 3], &row_sums[g + 3], l, &t[3]);
				}
			}

			for (q = 0; q < g0; q++)
				dst[q] = spu_splats(0u);
			for (q = g0; q < g1; q++)
				dst[q] = quad_out(&row_sums[q], row_none[q]);
			for (q = g1; q < ROW_QUADS; q++)
				dst[q] = spu_splats(0u);
		}
	}
	STAT(shade_ticks += t1 - spu_readch(SPU_RdDec));
	return kept;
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
		line.setup_ticks += setup_ticks;
		line.shade_ticks += shade_ticks;
		line.quad_setups += quad_setups;
		line.quad_lights += quad_lights;
		line.row_ticks += row_ticks;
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
	tiles_surface = culled_depth = culled_side = d_max = setup_ticks = shade_ticks = quad_setups = quad_lights = row_ticks = 0;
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

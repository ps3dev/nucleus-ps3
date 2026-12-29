/* The light job: deferred point and spot lights for the screen tiles it takes (src/light_params.h). */

#include <stddef.h>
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
#define TAG_MAP		12
#define H_NONE		0x3c00u			/* depth / zFar of 1 (half bits) and more: no surface */

typedef vector float vf;
typedef vector unsigned int vu;
typedef vector signed int vi;

#define INLINE		static inline __attribute__((always_inline))

/* a light, splatted */
typedef struct LightV {
	vf x, y, z, w;	/* position, 1 / range^2 */
	vf r, g, b, a;	/* colour / 2, mean */
	vf sx, sy, sz, sw;	/* the cone (NucleusLight::spot) */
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
#define BAND_ROWS	16				/* the rows whose shadows are worked out at a time */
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
#define SPLATTED	32
static LightV tile_lights[SPLATTED + 1];	/* the first ones splatted; the last: for one of the others, on use */
static uint8_t tile_spot[NUCLEUS_LIGHT_MAX];	/* ... is a spot light: 1, with a shadow 2 + its map */
static float radius[NUCLEUS_LIGHT_MAX];
/* the frame's lights 4 at a time, for culling: view position and radius (padding: behind the eye) */
static vf soa_x[NUCLEUS_LIGHT_MAX / 4], soa_y[NUCLEUS_LIGHT_MAX / 4], soa_z[NUCLEUS_LIGHT_MAX / 4],
	soa_r[NUCLEUS_LIGHT_MAX / 4];
/* the part of the tile each of its lights reaches: rows r0..r1, quad columns q0..q1 */
static uint8_t light_r0[NUCLEUS_LIGHT_MAX], light_r1[NUCLEUS_LIGHT_MAX];
static uint8_t light_q0[NUCLEUS_LIGHT_MAX], light_q1[NUCLEUS_LIGHT_MAX];
/* ... the same, 4 lights a vector, for building the rows' light lists (padding: no rows) */
static vu range_r0[NUCLEUS_LIGHT_MAX / 4], range_r1[NUCLEUS_LIGHT_MAX / 4];
static vu range_q0[NUCLEUS_LIGHT_MAX / 4], range_q1[NUCLEUS_LIGHT_MAX / 4];
static uint16_t row_list[NUCLEUS_LIGHT_MAX];	/* the lights reaching the row being lit */
static Quad row_quads[ROW_QUADS];
static Sum row_sums[ROW_QUADS];
static vu row_none[ROW_QUADS];
/* the tile's quad column edges (ndc x) and row edges (ndc y), and 1 / |their plane's normal| */
static union { vf v[(ROW_QUADS + 1 + 3) / 4]; float f[ROW_QUADS + 4]; } col_edge, col_inv;
static union { vf v[(TH + 1 + 3) / 4]; float f[TH + 4]; } row_edge, row_inv;
/* the job's diagnostics (NucleusLightCounters), kept in NUCLEUS_PROFILE builds only */
static uint32_t tiles_surface, d_min, d_max, culled_depth, culled_side, setup_ticks, shade_ticks, quad_setups,
	quad_lights, row_ticks, groups_tested, out_ticks, list_ticks, shadow_ticks, shadow_bytes, shadow_spans, shadow_skips;
static vu px_window, px_facing;
#ifdef NUCLEUS_PROFILE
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
	const vf vp00 = spu_splats(p00), vp11 = spu_splats(p11), vxl = spu_splats(xl), vxr = spu_splats(xr),
			 vyt = spu_splats(yt), vyb = spu_splats(yb), vnear = spu_splats(near), vfar = spu_splats(far);
	const vf nl = spu_splats(spu_extract(len, 0)), nr = spu_splats(spu_extract(len, 1)),
			 nt = spu_splats(spu_extract(len, 2)), nb = spu_splats(spu_extract(len, 3));
	uint32_t i, n = 0;
	(void)lights;

	/* 4 lights at a time; a light is kept unless it lies wholly before near, beyond far or
	 * outside a side plane (left: ndc x >= xl, right: ndc x <= xr, top: ndc y <= yt, bottom:
	 * ndc y >= yb) */
	for (i = 0; i < p->light_count; i += 4) {
		const vf x = soa_x[i / 4], y = soa_y[i / 4], z = soa_z[i / 4], r = soa_r[i / 4];
		const vf d = spu_sub(spu_splats(0.0f), z);
		const vu depth_out = spu_or(spu_cmpgt(vnear, spu_add(d, r)), spu_cmpgt(spu_sub(d, r), vfar));
		vu side_out = spu_cmpgt(spu_mul(spu_mul(r, nl), spu_splats(-1.0f)), spu_madd(vp00, x, spu_mul(vxl, z)));
		uint32_t keep;
		side_out = spu_or(side_out, spu_cmpgt(spu_mul(spu_mul(r, nr), spu_splats(-1.0f)),
											  spu_sub(spu_splats(0.0f), spu_madd(vp00, x, spu_mul(vxr, z)))));
		side_out = spu_or(side_out, spu_cmpgt(spu_mul(spu_mul(r, nt), spu_splats(-1.0f)),
											  spu_sub(spu_splats(0.0f), spu_madd(vp11, y, spu_mul(vyt, z)))));
		side_out = spu_or(side_out, spu_cmpgt(spu_mul(spu_mul(r, nb), spu_splats(-1.0f)),
											  spu_madd(vp11, y, spu_mul(vyb, z))));
#ifdef NUCLEUS_PROFILE
		{
			/* counted over the frame's lights only, not the padding */
			const uint32_t valid = p->light_count - i >= 4 ? 0xf : (0xf0u >> (p->light_count - i)) & 0xf;
			const uint32_t dbits = spu_extract(spu_gather(depth_out), 0) & valid;
			const uint32_t sbits = spu_extract(spu_gather(spu_andc(side_out, depth_out)), 0) & valid;
			culled_depth += __builtin_popcount(dbits);
			culled_side += __builtin_popcount(sbits);
		}
#endif
		keep = spu_extract(spu_gather(spu_nor(depth_out, side_out)), 0);	/* bit 3: lane 0 */
		if (keep) {
			if (keep & 8) tile_list[n++] = (uint16_t)i;
			if (keep & 4) tile_list[n++] = (uint16_t)(i + 1);
			if (keep & 2) tile_list[n++] = (uint16_t)(i + 2);
			if (keep & 1) tile_list[n++] = (uint16_t)(i + 3);
		}
	}
	return n;
}

INLINE void splat_light(LightV *v, const NucleusLight *l)
{
	const vf p = *(const vf *)l->position, c = *(const vf *)l->color, s = *(const vf *)l->spot;

	v->x = spu_splats(spu_extract(p, 0));
	v->y = spu_splats(spu_extract(p, 1));
	v->z = spu_splats(spu_extract(p, 2));
	v->w = spu_splats(spu_extract(p, 3));
	v->r = spu_splats(spu_extract(c, 0));
	v->g = spu_splats(spu_extract(c, 1));
	v->b = spu_splats(spu_extract(c, 2));
	v->a = spu_splats(spu_extract(c, 3));
	v->sx = spu_splats(spu_extract(s, 0));
	v->sy = spu_splats(spu_extract(s, 1));
	v->sz = spu_splats(spu_extract(s, 2));
	v->sw = spu_splats(spu_extract(s, 3));
}

/* light k of the tile: few tiles have more than are kept splatted, which take 192 bytes each */
INLINE const LightV *tile_light(const NucleusLight *lights, uint32_t k)
{
	if (__builtin_expect(k < SPLATTED, 1))
		return &tile_lights[k];
	splat_light(&tile_lights[SPLATTED], &lights[tile_list[k]]);
	return &tile_lights[SPLATTED];
}

INLINE vu depth_bits(vu lo, vu hi)
{
	return (vu)spu_shuffle(lo, hi, half_x);
}

/* 4 pixels' view positions from their G-buffer (lo: pixels 0, 1; hi: 2, 3); returns where there
 * is no surface */
INLINE vu quad_position(Quad *q, vu lo, vu hi, vf ndc_x, vf view_y, vf z_far, vf inv_p00)
{
	const vu dbits = depth_bits(lo, hi);
	const vf depth = spu_mul(positive_half_to_float(dbits), z_far);

	q->px = spu_mul(spu_mul(ndc_x, depth), inv_p00);
	q->py = spu_mul(view_y, depth);
	q->pz = spu_sub(spu_splats(0.0f), depth);
	return spu_cmpgt(dbits, spu_splats(H_NONE - 1));
}

/* ... and their octahedral normals */
INLINE void quad_normal(Quad *q, vu lo, vu hi)
{
	const vf zero = spu_splats(0.0f), one = spu_splats(1.0f);
	const vf ox = high_half_to_float((vu)spu_shuffle(lo, hi, high_y));
	const vf oy = high_half_to_float((vu)spu_shuffle(lo, hi, high_z));
	const vf nz = spu_sub(spu_sub(one, vabs(ox)), vabs(oy));
	const vu back = spu_cmpgt(zero, nz);
	const vf nx = spu_sel(ox, spu_mul(spu_sub(one, vabs(oy)), vsign(ox)), back);
	const vf ny = spu_sel(oy, spu_mul(spu_sub(one, vabs(ox)), vsign(oy)), back);
	const vf inv = rsqrt4(spu_madd(nx, nx, spu_madd(ny, ny, spu_mul(nz, nz))));

	q->nx = spu_mul(nx, inv);
	q->ny = spu_mul(ny, inv);
	q->nz = spu_mul(nz, inv);
}

/* ... and what else every light needs of them */
INLINE void quad_view(Quad *q, vu lo, vu hi)
{
	const vf px = q->px, py = q->py, pz = q->pz;
	/* towards the eye */
	const vf inv = spu_sub(spu_splats(0.0f), rsqrt4(spu_madd(px, px, spu_madd(py, py, spu_mul(pz, pz)))));

	q->vx = spu_mul(px, inv);
	q->vy = spu_mul(py, inv);
	q->vz = spu_mul(pz, inv);
	q->ndv = spu_madd(q->nx, q->vx, spu_madd(q->ny, q->vy, spu_mul(q->nz, q->vz)));
	q->m = positive_half_to_float((vu)spu_shuffle(lo, hi, half_w));	/* shininess */
}

/* all of it */
INLINE vu quad_setup(Quad *q, vu lo, vu hi, vf ndc_x, vf view_y, vf z_far, vf inv_p00)
{
	const vu none = quad_position(q, lo, hi, ndc_x, view_y, z_far, inv_p00);

	quad_normal(q, lo, hi);
	quad_view(q, lo, hi);
	return none;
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
 * |l + v|, where |l + v|^2 = 2 + 2 l.v. spot (a constant): times the cone factor
 * (saturate(sw - l . s) * shadow)^2 */
INLINE void quad_light(const Quad *q, Sum *s, const LightV *l, const ToLight *t, int spot, vf shadow)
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
	if (spot) {
		const vf one = spu_splats(1.0f);
		vf c = spu_nmsub(spu_madd(l->sx, dx, spu_madd(l->sy, dy, spu_mul(l->sz, dz))), rl, l->sw);
		c = (vf)spu_and((vu)c, spu_cmpgt(c, zero));
		c = spu_sel(c, one, spu_cmpgt(c, one));
		c = spu_mul(c, shadow);
		w2 = spu_mul(w2, spu_mul(c, c));
	}
	STAT(px_window = spu_sub(px_window, spu_cmpgt(window, zero));
		 px_facing = spu_sub(px_facing, spu_and(spu_cmpgt(window, zero), lit)));
	{
		const vf wd = spu_mul(w2, (vf)spu_and((vu)ndl, lit));
		s->r = spu_madd(wd, l->r, s->r);
		s->g = spu_madd(wd, l->g, s->g);
		s->b = spu_madd(wd, l->b, s->b);
		s->a = spu_madd(spu_mul(w2, spec), l->a, s->a);
	}
}

/* The shadowed spot lights' shadows on a band of the tile, a byte a pixel (255: lit), a vector a group of
 * quads: worked out light by light before its rows are lit (see light_shadow). */
static vector unsigned char shadow_mask[NUCLEUS_LIGHT_SHADOWS][BAND_ROWS][ROW_QUADS / GROUP];
/* a byte of it to a whole word: 255 is all ones, 1 as a fraction */

#define WORD_OF(b)	{ b, b, b, b, b + 1, b + 1, b + 1, b + 1, b + 2, b + 2, b + 2, b + 2, b + 3, b + 3, b + 3, b + 3 }
static const vector unsigned char mask_word[GROUP] = { WORD_OF(0), WORD_OF(4), WORD_OF(8), WORD_OF(12) };

/* one light over the row's quads q0..q1, GROUP quads at a time: independent chains for the
 * pipelines; a group without a pixel in the light's range is skipped (the sphere's box ignores
 * depth). spot: a constant, see quad_light. shadow: null (a constant), or the row's shadow_mask */
INLINE void light_groups(const LightV *l, uint32_t q0, uint32_t q1, int spot, const vector unsigned char *shadow)
{
	uint32_t g;
	for (g = q0 & ~(GROUP - 1); g <= q1; g += GROUP) {
		const vf zero = spu_splats(0.0f);
		vf sh[GROUP];
		ToLight t[GROUP];
		to_light(&t[0], &row_quads[g], l);
		to_light(&t[1], &row_quads[g + 1], l);
		to_light(&t[2], &row_quads[g + 2], l);
		to_light(&t[3], &row_quads[g + 3], l);
		STAT(groups_tested++);
		if (!any(spu_or(spu_or(spu_cmpgt(t[0].window, zero), spu_cmpgt(t[1].window, zero)),
						spu_or(spu_cmpgt(t[2].window, zero), spu_cmpgt(t[3].window, zero)))))
			continue;
		STAT(quad_lights += GROUP);
		if (shadow) {
			const vector unsigned char s = shadow[g / GROUP];
			sh[0] = spu_convtf((vu)spu_shuffle(s, s, mask_word[0]), 32);
			sh[1] = spu_convtf((vu)spu_shuffle(s, s, mask_word[1]), 32);
			sh[2] = spu_convtf((vu)spu_shuffle(s, s, mask_word[2]), 32);
			sh[3] = spu_convtf((vu)spu_shuffle(s, s, mask_word[3]), 32);
		} else {
			sh[0] = sh[1] = sh[2] = sh[3] = spu_splats(1.0f);
		}
		quad_light(&row_quads[g], &row_sums[g], l, &t[0], spot, sh[0]);
		quad_light(&row_quads[g + 1], &row_sums[g + 1], l, &t[1], spot, sh[1]);
		quad_light(&row_quads[g + 2], &row_sums[g + 2], l, &t[2], spot, sh[2]);
		quad_light(&row_quads[g + 3], &row_sums[g + 3], l, &t[3], spot, sh[3]);
	}
}

/* x (>= 0) as round(min(x, 1) * 255) in the top byte of each word: the conversion saturates */
INLINE vu top_byte(vf x)
{
	return spu_convtu(spu_madd(x, spu_splats(255.0f / 256.0f), spu_splats(0.5f / 256.0f)), 32);
}

/* the top bytes of a, r (into bytes 0, 1 of each word) and g, b (into bytes 2, 3) */
static const vector unsigned char pack_hi = { 0, 16, 0x80, 0x80, 4, 20, 0x80, 0x80, 8, 24, 0x80, 0x80, 12, 28, 0x80, 0x80 };
static const vector unsigned char pack_lo = { 0x80, 0x80, 0, 16, 0x80, 0x80, 4, 20, 0x80, 0x80, 8, 24, 0x80, 0x80, 12, 28 };

INLINE vu quad_out(const Sum *s, vu none)
{
	const vu ar = (vu)spu_shuffle(top_byte(s->a), top_byte(s->r), pack_hi);
	const vu gb = (vu)spu_shuffle(top_byte(s->g), top_byte(s->b), pack_lo);
	return spu_andc(spu_or(ar, gb), none);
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

/* Half resolution (NucleusLightParams::half_res): the samples are the top left pixels of the
 * 2 x 2 blocks, 8 quads of them to a row of samples. A pixel takes the samples around it as
 * bilinear filtering would (pixel 2i: sample i; 2i + 1: samples i and i + 1, likewise down), each
 * weighted by 1 / (EPS + |its depth - the pixel's| / the pixel's depth)^2: a sample on another
 * surface counts next to nothing, and where all are, the nearest in depth decides. At the tile's
 * right and bottom edge the samples past it are missing: the pixels there take the last ones. */
#define HALF_QUADS	(ROW_QUADS / 2)
#define HALF_EPS	0.02f

typedef struct HalfSample {
	vf r, g, b, a;	/* the light summed (zero where there is no surface) */
	vf d;			/* depth / zFar (no surface: far away) */
} HalfSample;

#define MAP_BYTES	(20 * 1024)
#define MAP_ROWS	512				/* rows of the map a half tile takes at most */

typedef struct BandQuad {
	vf x, y;	/* in the map; x -1: not lit */
	vu depth;	/* the pixels' own, as the map's texels; 0: not lit */
} BandQuad;

typedef struct Span {
	uint16_t first, last;
} Span;

/* the shadows' buffers (see light_shadow) are done with before the rows are lit, which the
 * half-resolution samples are for: they share their memory */
static union {
	struct {
		vu map_part[MAP_BYTES / 16];	/* spans, until it is loaded */
		BandQuad band[BAND_ROWS][ROW_QUADS];
	} s;
	HalfSample half[TH / 2][HALF_QUADS + 1];	/* a row of samples, and past it a copy of its last */
} pool __attribute__((aligned(128)));
#define map_part		pool.s.map_part
#define band			pool.s.band
#define half_samples	pool.half

/* the first pixel of each of two vectors (8 bytes each): the samples of 4 pixels' G-buffer */
static const vector unsigned char take_even = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
/* a quad's samples from half quads c and c + 1, the quad's index even or odd: the left tap of
 * pixels 0..3 (2i, 2i, 2i + 1, 2i + 1) and the right (2i, 2i + 1, 2i + 1, 2i + 2) */
static const vector unsigned char tap_l[2] = {
	{ 0, 1, 2, 3, 0, 1, 2, 3, 4, 5, 6, 7, 4, 5, 6, 7 },
	{ 8, 9, 10, 11, 8, 9, 10, 11, 12, 13, 14, 15, 12, 13, 14, 15 } };
static const vector unsigned char tap_r[2] = {
	{ 0, 1, 2, 3, 4, 5, 6, 7, 4, 5, 6, 7, 8, 9, 10, 11 },
	{ 8, 9, 10, 11, 12, 13, 14, 15, 12, 13, 14, 15, 16, 17, 18, 19 } };

INLINE void half_quad_in(const vu *s, vu *lo, vu *hi)
{
	*lo = (vu)spu_shuffle(s[0], s[1], take_even);
	*hi = (vu)spu_shuffle(s[2], s[3], take_even);
}

INLINE void half_tap(Sum *s, vf *wsum, const HalfSample *a, vector unsigned char pat, vf dp, vf inv_dp)
{
	const vf d = spu_shuffle(a[0].d, a[1].d, pat);
	const vf rel = spu_madd(vabs(spu_sub(d, dp)), inv_dp, spu_splats(HALF_EPS));
	const vf w = spu_re(spu_mul(rel, rel));
	*wsum = spu_add(*wsum, w);
	s->r = spu_madd(w, spu_shuffle(a[0].r, a[1].r, pat), s->r);
	s->g = spu_madd(w, spu_shuffle(a[0].g, a[1].g, pat), s->g);
	s->b = spu_madd(w, spu_shuffle(a[0].b, a[1].b, pat), s->b);
	s->a = spu_madd(w, spu_shuffle(a[0].a, a[1].a, pat), s->a);
}

/* 4 neighbouring quads from the samples (two rows of them: u, else t only); k0 a multiple of 4 */
INLINE void half_fill4(const vu *src, vu *dst, const HalfSample *t, const HalfSample *u, uint32_t k0, int two)
{
	const vf zero = spu_splats(0.0f);
	vu dbits[4];
	vf dp[4], inv[4], wsum[4];
	Sum sum[4];
	uint32_t j;

	for (j = 0; j < 4; j++) {
		dbits[j] = depth_bits(src[2 * (k0 + j)], src[2 * (k0 + j) + 1]);
		dp[j] = positive_half_to_float(dbits[j]);
		inv[j] = spu_re(dp[j]);
		wsum[j] = spu_splats(1e-30f);
		sum[j].r = sum[j].g = sum[j].b = sum[j].a = zero;
	}
	for (j = 0; j < 4; j++)
		half_tap(&sum[j], &wsum[j], &t[(k0 + j) / 2], tap_l[j & 1], dp[j], inv[j]);
	for (j = 0; j < 4; j++)
		half_tap(&sum[j], &wsum[j], &t[(k0 + j) / 2], tap_r[j & 1], dp[j], inv[j]);
	if (two) {
		for (j = 0; j < 4; j++)
			half_tap(&sum[j], &wsum[j], &u[(k0 + j) / 2], tap_l[j & 1], dp[j], inv[j]);
		for (j = 0; j < 4; j++)
			half_tap(&sum[j], &wsum[j], &u[(k0 + j) / 2], tap_r[j & 1], dp[j], inv[j]);
	}
	for (j = 0; j < 4; j++) {
		const vf n = spu_re(wsum[j]);
		sum[j].r = spu_mul(sum[j].r, n);
		sum[j].g = spu_mul(sum[j].g, n);
		sum[j].b = spu_mul(sum[j].b, n);
		sum[j].a = spu_mul(sum[j].a, n);
		dst[k0 + j] = quad_out(&sum[j], spu_cmpgt(dbits[j], spu_splats(H_NONE - 1)));
	}
}

/* the tile's pixels from its samples (half_samples' light, set by shade_tile; half_lit: the rows
 * of samples any light reached) */
static uint8_t half_lit[TH / 2];

static void half_fill(const vu *in, vu *out, uint32_t rows)
{
	const uint32_t hrows = (rows + 1) / 2;
	uint32_t r, c, y, k;

	for (r = 0; r < hrows; r++) {
		const vu *src = in + 2 * r * (TW / 2);
		HalfSample *h = half_samples[r];
		for (c = 0; c < HALF_QUADS; c++) {
			vu lo, hi, dbits;
			half_quad_in(src + 4 * c, &lo, &hi);
			dbits = depth_bits(lo, hi);
			h[c].d = spu_sel(positive_half_to_float(dbits), spu_splats(1e10f), spu_cmpgt(dbits, spu_splats(H_NONE - 1)));
		}
		h[HALF_QUADS].r = spu_splats(spu_extract(h[HALF_QUADS - 1].r, 3));
		h[HALF_QUADS].g = spu_splats(spu_extract(h[HALF_QUADS - 1].g, 3));
		h[HALF_QUADS].b = spu_splats(spu_extract(h[HALF_QUADS - 1].b, 3));
		h[HALF_QUADS].a = spu_splats(spu_extract(h[HALF_QUADS - 1].a, 3));
		h[HALF_QUADS].d = spu_splats(spu_extract(h[HALF_QUADS - 1].d, 3));
	}
	for (y = 0; y < rows; y++) {
		const uint32_t r0 = y / 2, r1 = (y & 1) && r0 + 1 < hrows ? r0 + 1 : r0;
		const vu *src = in + y * (TW / 2);
		vu *dst = out + y * ROW_QUADS;
		if (!half_lit[r0] && !half_lit[r1]) {
			for (k = 0; k < ROW_QUADS; k++)
				dst[k] = spu_splats(0u);
		} else if (r1 == r0) {
			const HalfSample *t = half_samples[r0];
			for (k = 0; k < ROW_QUADS; k += 4)
				half_fill4(src, dst, t, t, k, 0);
		} else {
			const HalfSample *t = half_samples[r0], *u = half_samples[r1];
			for (k = 0; k < ROW_QUADS; k += 4)
				half_fill4(src, dst, t, u, k, 1);
		}
	}
}

/* lights one tile from in to out; returns the lights that reached it. A tile without a surface
 * is left unwritten (tile_surface 0): nothing samples the light buffer there. */
/* the band's surfaces, decoded once for all of its shadows and then for the lights */
typedef struct Surface {
	vf px, py, pz, nx, ny, nz;	/* as in Quad; px FAR_AWAY: no surface there, no light reaches it */
} Surface;
#define FAR_AWAY	1e15f
static Surface surfaces[BAND_ROWS][ROW_QUADS];

/* The spot lights' shadows. For each light with a map (NucleusSpotShadow) and each band of the
 * tile: where its pixels fall in the map (band), that part of the map loaded into map_part, and the
 * 4 texels around each pixel compared and blended, as the GPU's filter does. Pixels the light does
 * not reach get no part of the map and any value: their light is 0.
 *
 * The part is the box around the pixels, when that fits. On a depth edge or a surface seen edge on
 * it does not, though few of its texels are used: then each row of the map gets the span its pixels
 * need. If even that is too much, only every 2nd, 4th ... row stands for its neighbours.
 *
 * Most pixels are lit: a group no farther from the light than all of the loaded part is done with one
 * test. */
static uint8_t band_lit[BAND_ROWS][ROW_QUADS / GROUP];	/* the group has a lit pixel */
static mfc_list_element_t map_list[MAP_ROWS] __attribute__((aligned(16)));
static uint32_t map_row[MAP_ROWS];		/* where a row's texel 0 would lie in LS (spans) */

typedef struct ShadowV {
	vf m[4][4], offset, x0, x1, y1;
} ShadowV;

/* how the band's texels are found: in a box at base + row * stride + 4 * column, or by map_row */
typedef struct MapPart {
	vu base, stride;	/* a box */
	vu first;			/* spans: map_row[(row - first) >> shift] */
	uint32_t shift;
	uint32_t bytes;		/* loaded */
} MapPart;

INLINE vf row_dot(const vf *m, vf x, vf y, vf z)
{
	return spu_madd(m[0], x, spu_madd(m[1], y, spu_madd(m[2], z, m[3])));
}

INLINE vf clamp4(vf x, vf lo, vf hi)
{
	x = spu_sel(x, lo, spu_cmpgt(lo, x));
	return spu_sel(x, hi, spu_cmpgt(x, hi));
}

/* those of 4 pixels the light reaches; rl: 1 / their distance to it */
INLINE vu band_lights(const Quad *q, const ToLight *t, const LightV *l, vf *rl)
{
	const vf zero = spu_splats(0.0f);
	const vf ndl = spu_madd(q->nx, t->dx, spu_madd(q->ny, t->dy, spu_mul(q->nz, t->dz)));
	vf cone;

	*rl = rsqrt4(t->d2);
	cone = spu_nmsub(spu_madd(l->sx, t->dx, spu_madd(l->sy, t->dy, spu_mul(l->sz, t->dz))), *rl, l->sw);
	return spu_and(spu_and(spu_cmpgt(t->window, zero), spu_cmpgt(ndl, zero)), spu_cmpgt(cone, zero));
}

/* where 4 pixels, dist from the light, fall in the map */
INLINE void band_quad(BandQuad *b, const Quad *q, vf dist, vu lit, const ShadowV *s)
{
	const vf o = spu_mul(dist, s->offset);
	const vf x = spu_madd(q->nx, o, q->px), y = spu_madd(q->ny, o, q->py), z = spu_madd(q->nz, o, q->pz);
	const vf w = row_dot(s->m[3], x, y, z);
	vf iw = spu_re(w);

	iw = spu_madd(spu_nmsub(w, iw, spu_splats(1.0f)), iw, iw);
	b->depth = spu_and(spu_convtu(spu_mul(row_dot(s->m[2], x, y, z), iw), 32), spu_and(lit, spu_splats(0xffffff00u)));
	b->y = clamp4(spu_mul(row_dot(s->m[1], x, y, z), iw), spu_splats(0.0f), s->y1);
	b->x = spu_sel(spu_splats(-1.0f), clamp4(spu_mul(row_dot(s->m[0], x, y, z), iw), s->x0, s->x1), lit);
}

/* 2 texels next to each other at a byte address, into words 0, 1: only the last word of a vector
 * has its neighbour in the next one, as its first */
INLINE vu texels2(uint32_t a)
{
	static const vu first = { 0xffffffffu, 0, 0, 0 };
	const qword q0 = si_lqd(si_from_uint(a), 0), q1 = si_lqd(si_from_uint(a + 4), 0);

	return (vu)si_rotqby(si_selb(q0, q1, (qword)first), si_from_uint(a));
}

/* the light's share at 4 pixels, 0..1; spans: a constant */
INLINE vf band_shadow(const BandQuad *b, const MapPart *m, int spans)
{
	static const vector unsigned char pair = { 0, 1, 2, 3, 16, 17, 18, 19, 4, 5, 6, 7, 20, 21, 22, 23 };
	static const vector unsigned char low = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	static const vector unsigned char high = { 8, 9, 10, 11, 12, 13, 14, 15, 24, 25, 26, 27, 28, 29, 30, 31 };
	const vu one = (vu)spu_splats(1.0f);
	const vu ix = spu_convtu(b->x, 0), iy = spu_convtu(b->y, 0);
	const vf fx = spu_sub(b->x, spu_convtf(ix, 0)), fy = spu_sub(b->y, spu_convtf(iy, 0));
	const vu column = spu_sl(ix, 2);
	vu a, c, t01, t23, u01, u23;
	vf top, bottom, l0, l1;

	if (spans) {
		const vu r0 = spu_rlmask(spu_sub(iy, m->first), -(int)m->shift);
		const vu r1 = spu_rlmask(spu_sub(spu_add(iy, spu_splats(1u)), m->first), -(int)m->shift);
		const uint32_t mask = MAP_ROWS - 1;		/* pixels the light does not reach: any row */
		a = spu_promote(map_row[spu_extract(r0, 0) & mask], 0);
		a = spu_insert(map_row[spu_extract(r0, 1) & mask], a, 1);
		a = spu_insert(map_row[spu_extract(r0, 2) & mask], a, 2);
		a = spu_insert(map_row[spu_extract(r0, 3) & mask], a, 3);
		c = spu_promote(map_row[spu_extract(r1, 0) & mask], 0);
		c = spu_insert(map_row[spu_extract(r1, 1) & mask], c, 1);
		c = spu_insert(map_row[spu_extract(r1, 2) & mask], c, 2);
		c = spu_insert(map_row[spu_extract(r1, 3) & mask], c, 3);
		a = spu_add(a, column);
		c = spu_add(c, column);
	} else {
		a = spu_add(spu_add((vu)spu_mulo((vector unsigned short)iy, (vector unsigned short)m->stride), column), m->base);
		c = spu_add(a, m->stride);
	}
	t01 = spu_shuffle(texels2(spu_extract(a, 0)), texels2(spu_extract(a, 1)), pair);
	t23 = spu_shuffle(texels2(spu_extract(a, 2)), texels2(spu_extract(a, 3)), pair);
	u01 = spu_shuffle(texels2(spu_extract(c, 0)), texels2(spu_extract(c, 1)), pair);
	u23 = spu_shuffle(texels2(spu_extract(c, 2)), texels2(spu_extract(c, 3)), pair);
	/* lit where the map's depth is not nearer than the pixel's */
	l0 = (vf)spu_andc(one, spu_cmpgt(b->depth, spu_or(spu_shuffle(t01, t23, low), spu_splats(0xffu))));
	l1 = (vf)spu_andc(one, spu_cmpgt(b->depth, spu_or(spu_shuffle(t01, t23, high), spu_splats(0xffu))));
	top = spu_madd(spu_sub(l1, l0), fx, l0);
	l0 = (vf)spu_andc(one, spu_cmpgt(b->depth, spu_or(spu_shuffle(u01, u23, low), spu_splats(0xffu))));
	l1 = (vf)spu_andc(one, spu_cmpgt(b->depth, spu_or(spu_shuffle(u01, u23, high), spu_splats(0xffu))));
	bottom = spu_madd(spu_sub(l1, l0), fx, l0);
	return spu_madd(spu_sub(bottom, top), fy, top);
}

/* the nearest of the part's texels: what is no farther from the light is lit, whatever its texels */
INLINE vu part_nearest(uint32_t bytes)
{
	vu m[4] = { spu_splats(~0u), spu_splats(~0u), spu_splats(~0u), spu_splats(~0u) };
	const vu *t = map_part, *end = t + bytes / 16;
	uint32_t k;

	while (((uintptr_t)end - (uintptr_t)t) & 48) {
		m[0] = spu_sel(m[0], *t, spu_cmpgt(m[0], *t));
		t++;
	}
	for (; t != end; t += 4)
#pragma GCC unroll 4
		for (k = 0; k < 4; k++)
			m[k] = spu_sel(m[k], t[k], spu_cmpgt(m[k], t[k]));
	m[0] = spu_sel(m[0], m[1], spu_cmpgt(m[0], m[1]));
	m[2] = spu_sel(m[2], m[3], spu_cmpgt(m[2], m[3]));
	m[0] = spu_sel(m[0], m[2], spu_cmpgt(m[0], m[2]));
	m[1] = spu_rlqwbyte(m[0], 8);
	m[0] = spu_sel(m[0], m[1], spu_cmpgt(m[0], m[1]));
	m[1] = spu_rlqwbyte(m[0], 4);
	return spu_or(spu_splats(spu_extract(spu_sel(m[0], m[1], spu_cmpgt(m[0], m[1])), 0)), spu_splats(0xffu));
}

INLINE float lowest(vf v)
{
	v = spu_sel(v, spu_rlqwbyte(v, 8), spu_cmpgt(v, spu_rlqwbyte(v, 8)));
	v = spu_sel(v, spu_rlqwbyte(v, 4), spu_cmpgt(v, spu_rlqwbyte(v, 4)));
	return spu_extract(v, 0);
}

/* the band's rows r0..r1 and groups g0..g1: starts loading the spans of the map's rows y0..y1 */
static void load_spans(const NucleusLightParams *p, MapPart *m, uint32_t r0, uint32_t r1, uint32_t g0, uint32_t g1,
					   uint32_t y0, uint32_t y1)
{
	Span *span = (Span *)map_part;
	uint32_t shift = 0, rows, first, r, q, k, bytes, used;

	STAT(shadow_spans++);
	while ((y1 >> shift) - (y0 >> shift) >= MAP_ROWS)
		shift++;
	for (;; shift++) {
		first = (y0 >> shift) << shift;
		rows = ((y1 - first) >> shift) + 1;
		for (r = 0; r < rows; r++) {
			span[r].first = 0xffff;
			span[r].last = 0;
		}
		for (r = r0; r <= r1; r++) {
			for (q = g0 * GROUP; q < (g1 + 1) * GROUP; q++) {
				const vi x = spu_convts(band[r][q].x, 0), y = spu_convts(band[r][q].y, 0);
				if (!band_lit[r][q / GROUP])
					continue;
				for (k = 0; k < 4; k++) {
					const int32_t px = spu_extract(x, k);
					const uint32_t t = (uint32_t)spu_extract(y, k) - first;
					Span *a, *b;
					if (px < 0)
						continue;
					a = &span[t >> shift];
					b = &span[(t + 1) >> shift];
					if (px < a->first) a->first = (uint16_t)px;
					if (px >= a->last) a->last = (uint16_t)(px + 1);
					if (px < b->first) b->first = (uint16_t)px;
					if (px >= b->last) b->last = (uint16_t)(px + 1);
				}
			}
		}
		bytes = 0;
		for (r = 0; r < rows; r++)
			if (span[r].last)
				bytes += ((span[r].last | 3u) + 1 - (span[r].first & ~3u)) * 4;
		if (bytes <= MAP_BYTES)
			break;
	}
	STAT(shadow_skips += shift != 0; shadow_bytes += bytes);
	bytes = used = 0;
	for (r = 0; r < rows; r++) {
		const uint32_t c = span[r].first & ~3u, size = ((span[r].last | 3u) + 1 - c) * 4;
		if (!span[r].last)
			continue;
		map_list[used].notify = 0;
		map_list[used].reserved = 0;
		map_list[used].size = size;
		map_list[used].eal = (uint32_t)(p->map_ea + (uint64_t)(first + (r << shift)) * p->map_pitch + c * 4);
		map_row[r] = (uint32_t)map_part + bytes - c * 4;
		bytes += size;
		used++;
	}
	mfc_getl(map_part, p->map_ea, map_list, used * sizeof(mfc_list_element_t), TAG_MAP, 0, 0);
	m->first = spu_splats(first);
	m->bytes = bytes;
	m->shift = shift;
}

/* decodes the band's rows r0..r1: top is its first row (of samples, at half resolution) */
static void band_surfaces(const NucleusLightParams *p, uint32_t top, uint32_t r0, uint32_t r1, uint32_t x0, uint32_t y0,
						  const vu *in)
{
	const int half = p->half_res != 0;
	const vf lane_full = { 0.5f, 1.5f, 2.5f, 3.5f }, lane_half = { 0.5f, 2.5f, 4.5f, 6.5f };
	const float px_quad = half ? 8.0f : 4.0f;
	const vf ndc_scale = spu_splats(2.0f / p->width), step = spu_mul(spu_splats(px_quad), ndc_scale);
	const vf inv_p00 = spu_splats(1.0f / p->p00), z_far = spu_splats(p->z_far);
	const uint32_t quads = half ? HALF_QUADS : ROW_QUADS;
	uint32_t r, q, j;

	for (r = r0; r <= r1; r++) {
		const uint32_t row = half ? 2 * (top + r) : top + r;
		const vu *src = in + row * (TW / 2);
		const vf view_y = spu_splats((1.0f - 2.0f * (y0 + row + 0.5f) / p->height) / p->p11);
		vf ndc_x = spu_madd(spu_add(spu_splats((float)x0), half ? lane_half : lane_full), ndc_scale, spu_splats(-1.0f));

		for (q = 0; q < quads; q += GROUP, ndc_x = spu_madd(spu_splats((float)GROUP), step, ndc_x)) {
			Quad d[GROUP];
			vu none[GROUP];
#pragma GCC unroll 4
			for (j = 0; j < GROUP; j++) {
				vu lo, hi;
				if (half) {
					half_quad_in(src + 4 * (q + j), &lo, &hi);
				} else {
					lo = src[2 * (q + j)];
					hi = src[2 * (q + j) + 1];
				}
				none[j] = quad_position(&d[j], lo, hi, spu_madd(spu_splats((float)j), step, ndc_x), view_y, z_far, inv_p00);
				quad_normal(&d[j], lo, hi);
			}
#pragma GCC unroll 4
			for (j = 0; j < GROUP; j++) {
				Surface *o = &surfaces[r][q + j];
				o->px = spu_sel(d[j].px, spu_splats(FAR_AWAY), none[j]);
				o->py = d[j].py;
				o->pz = d[j].pz;
				o->nx = d[j].nx;
				o->ny = d[j].ny;
				o->nz = d[j].nz;
			}
		}
	}
}

INLINE void surface_quad(Quad *q, const Surface *s)
{
	q->px = s->px;
	q->py = s->py;
	q->pz = s->pz;
	q->nx = s->nx;
	q->ny = s->ny;
	q->nz = s->nz;
}

/* light k of the tile, whose map is s: its shadows on the band from row top on into mask */
static void light_shadow(const NucleusLightParams *p, const NucleusLight *lights, const NucleusSpotShadow *s, uint32_t k,
						 vector unsigned char (*mask)[ROW_QUADS / GROUP], uint32_t top)
{
	static const vector unsigned char bytes2 = { 0, 4, 8, 12, 16, 20, 24, 28, 0, 4, 8, 12, 16, 20, 24, 28 };
	static const vector unsigned char halves = { 0, 1, 2, 3, 4, 5, 6, 7, 16, 17, 18, 19, 20, 21, 22, 23 };
	const uint32_t g0 = light_q0[k] / GROUP, g1 = light_q1[k] / GROUP;
	const uint32_t r0 = light_r0[k] > top ? light_r0[k] - top : 0;
	const uint32_t r1 = light_r1[k] < top + BAND_ROWS - 1 ? light_r1[k] - top : BAND_ROWS - 1;
	vf xlo = spu_splats(1e6f), ylo = xlo, xhi = xlo, yhi = xlo;	/* xhi, yhi: negated */
	uint32_t i, j, r, g, c0, c1, m0, m1, size;
	int spans;
	MapPart part;
	const LightV l = *tile_light(lights, k);
	ShadowV v;
	vu nearest;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 4; j++)
			v.m[i][j] = spu_splats(s->rows[i][j]);
	v.offset = spu_splats(s->offset);
	v.x0 = spu_splats(s->x0);
	v.x1 = spu_splats(s->x1);
	v.y1 = spu_splats(s->y1);

	for (r = r0; r <= r1; r++) {
		for (g = g0; g <= g1; g++) {
			BandQuad *b = &band[r][g * GROUP];
			Quad q[GROUP];
			ToLight t[GROUP];
			vu lit[GROUP];
			vf rl[GROUP];

			/* first those in the light's range, then those it shines on */
			band_lit[r][g] = 0;
			for (j = 0; j < GROUP; j++) {
				surface_quad(&q[j], &surfaces[r][g * GROUP + j]);
				to_light(&t[j], &q[j], &l);
				lit[j] = spu_cmpgt(t[j].window, spu_splats(0.0f));
			}
			if (!any(spu_or(spu_or(lit[0], lit[1]), spu_or(lit[2], lit[3]))))
				continue;
			for (j = 0; j < GROUP; j++)
				lit[j] = band_lights(&q[j], &t[j], &l, &rl[j]);
			if (!any(spu_or(spu_or(lit[0], lit[1]), spu_or(lit[2], lit[3]))))
				continue;
			band_lit[r][g] = 1;
			for (j = 0; j < GROUP; j++)
				band_quad(&b[j], &q[j], spu_mul(t[j].d2, rl[j]), lit[j], &v);
			for (j = 0; j < GROUP; j++) {
				/* pixels not lit: past either end, whichever is asked for */
				const vf big = spu_splats(1e6f);
				const vf x = spu_sel(big, b[j].x, lit[j]), y = spu_sel(big, b[j].y, lit[j]);
				const vf nx = spu_sel(big, spu_sub(spu_splats(0.0f), b[j].x), lit[j]);
				const vf ny = spu_sel(big, spu_sub(spu_splats(0.0f), b[j].y), lit[j]);
				xlo = spu_sel(xlo, x, spu_cmpgt(xlo, x));
				ylo = spu_sel(ylo, y, spu_cmpgt(ylo, y));
				xhi = spu_sel(xhi, nx, spu_cmpgt(xhi, nx));
				yhi = spu_sel(yhi, ny, spu_cmpgt(yhi, ny));
			}
		}
	}
	if (lowest(xlo) > 1e5f)
		return;	/* the light reaches none of them */

	/* the part of the map: columns c0..c1 (whole vectors), rows m0..m1 */
	c0 = (uint32_t)lowest(xlo) & ~3u;
	c1 = ((uint32_t)-lowest(xhi) + 1) | 3u;
	m0 = (uint32_t)lowest(ylo);
	m1 = (uint32_t)-lowest(yhi) + 1;
	size = (c1 + 1 - c0) * 4;
	spans = m1 - m0 >= MAP_ROWS || (m1 - m0 + 1) * size > MAP_BYTES;
	if (spans) {
		load_spans(p, &part, r0, r1, g0, g1, m0, m1);
	} else {
		const uint64_t ea = p->map_ea + (uint64_t)m0 * p->map_pitch + c0 * 4;
		for (r = 0; r <= m1 - m0; r++) {
			map_list[r].notify = 0;
			map_list[r].reserved = 0;
			map_list[r].size = size;
			map_list[r].eal = (uint32_t)(ea + (uint64_t)r * p->map_pitch);
		}
		mfc_getl(map_part, ea, map_list, r * sizeof(mfc_list_element_t), TAG_MAP, 0, 0);
		STAT(shadow_bytes += r * size);
		part.base = spu_splats((uint32_t)map_part - m0 * size - c0 * 4);
		part.stride = spu_splats(size);
		part.first = part.base;
		part.shift = 0;
		part.bytes = r * size;
	}
	wait_tags(1 << TAG_MAP);
	nearest = part_nearest(part.bytes);

	for (r = r0; r <= r1; r++) {
		for (g = g0; g <= g1; g++) {
			const BandQuad *b = &band[r][g * GROUP];
			vf sh[GROUP];
			if (!band_lit[r][g])
				continue;
			mask[r][g] = spu_splats((unsigned char)255);
			if (!any(spu_or(spu_or(spu_cmpgt(b[0].depth, nearest), spu_cmpgt(b[1].depth, nearest)),
							spu_or(spu_cmpgt(b[2].depth, nearest), spu_cmpgt(b[3].depth, nearest)))))
				continue;
			if (spans)
				for (j = 0; j < GROUP; j++)
					sh[j] = band_shadow(&b[j], &part, 1);
			else
				for (j = 0; j < GROUP; j++)
					sh[j] = band_shadow(&b[j], &part, 0);
			mask[r][g] = (vector unsigned char)spu_shuffle(spu_shuffle(top_byte(sh[0]), top_byte(sh[1]), bytes2),
														   spu_shuffle(top_byte(sh[2]), top_byte(sh[3]), bytes2), halves);
		}
	}
}

static uint32_t band_r0, band_r1;	/* the band's decoded rows */

/* the shadows on the tile's band from row top on, light by light */
static void band_shadows(const NucleusLightParams *p, const NucleusLight *lights, uint32_t count, uint32_t top,
						 uint32_t rows, uint32_t x0, uint32_t y0, const vu *in)
{
	const NucleusSpotShadow *shadows = (const NucleusSpotShadow *)(lights + p->light_count);
	const uint32_t end = (top + BAND_ROWS < rows ? top + BAND_ROWS : rows) - 1;
	uint32_t k, r0 = end + 1, r1 = 0;

	for (k = 0; k < count; k++) {
		if (tile_spot[k] > 1 && light_r0[k] <= end && light_r1[k] >= top) {
			r0 = light_r0[k] < r0 ? light_r0[k] : r0;
			r1 = light_r1[k] > r1 ? light_r1[k] : r1;
		}
	}
	band_r0 = 1;
	band_r1 = 0;
	if (r0 > end)
		return;
	band_r0 = r0 > top ? r0 - top : 0;
	band_r1 = (r1 < end ? r1 : end) - top;
	band_surfaces(p, top, band_r0, band_r1, x0, y0, in);
	for (k = 0; k < count; k++)
		if (tile_spot[k] > 1 && light_r0[k] <= end && light_r1[k] >= top)
			light_shadow(p, lights, &shadows[tile_spot[k] - 2], k, shadow_mask[tile_spot[k] - 2], top);
}

static int tile_surface;

static uint32_t shade_tile(const NucleusLightParams *p, const NucleusLight *lights, uint32_t x0, uint32_t y0,
						   uint32_t rows, const vu *in, vu *out)
{
	const uint32_t quads = rows * ROW_QUADS;
	vu dmin = spu_splats(0xffffffffu), dmax = spu_splats(0u);
	uint32_t q, lo, hi, n, row, k, kept;
#ifdef NUCLEUS_PROFILE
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
			if (!light_range(p, l, kept, tile_list[k], rows))
				continue;
			tile_spot[kept] = l->spot[0] != 0.0f || l->spot[1] != 0.0f || l->spot[2] != 0.0f || l->spot[3] != 1.0f;
			if (tile_list[k] < p->shadow_count)
				tile_spot[kept] = (uint8_t)(2 + tile_list[k]);
			if (kept < SPLATTED)
				splat_light(&tile_lights[kept], l);
			tile_list[kept] = tile_list[k];
			kept++;
		}
	}
	if (p->half_res) {
		/* to rows of samples and their quads (a sample stands for the pixels after it too) */
		const uint32_t last = (rows + 1) / 2 - 1;
		for (k = 0; k < kept; k++) {
			const uint32_t r1 = (light_r1[k] + 1u) / 2, q1 = (light_q1[k] + 1u) / 2;
			light_r0[k] = (uint8_t)(light_r0[k] / 2);
			light_r1[k] = (uint8_t)(r1 > last ? last : r1);
			light_q0[k] = (uint8_t)(light_q0[k] / 2);
			light_q1[k] = (uint8_t)(q1 > HALF_QUADS - 1 ? HALF_QUADS - 1 : q1);
		}
	}
	for (k = 0; k < kept; k++) {
		range_r0[k / 4] = spu_insert((uint32_t)light_r0[k], range_r0[k / 4], k & 3);
		range_r1[k / 4] = spu_insert((uint32_t)light_r1[k], range_r1[k / 4], k & 3);
		range_q0[k / 4] = spu_insert((uint32_t)light_q0[k], range_q0[k / 4], k & 3);
		range_q1[k / 4] = spu_insert((uint32_t)light_q1[k], range_q1[k / 4], k & 3);
	}
	for (; k & 3; k++) {
		range_r0[k / 4] = spu_insert(255u, range_r0[k / 4], k & 3);
		range_r1[k / 4] = spu_insert(0u, range_r1[k / 4], k & 3);
	}
	tile_surface = lo != 0xffffffffu;
	if (!kept) {
		if (tile_surface)
			for (q = 0; q < quads; q++)
				out[q] = spu_splats(0u);
		STAT(setup_ticks += t0 - spu_readch(SPU_RdDec));
		return 0;
	}
#ifdef NUCLEUS_PROFILE
	t1 = spu_readch(SPU_RdDec);
	setup_ticks += t0 - t1;
#endif

	{
		/* half resolution: rows of samples, of HALF_QUADS quads each, a sample every other pixel */
		const int half = p->half_res != 0;
		const uint32_t lrows = half ? (rows + 1) / 2 : rows, rquads = half ? HALF_QUADS : ROW_QUADS;
		const vf lane_full = { 0.5f, 1.5f, 2.5f, 3.5f }, lane_half = { 0.5f, 2.5f, 4.5f, 6.5f };
		const vf lane = half ? lane_half : lane_full;
		const vf ndc_scale = spu_splats(2.0f / p->width);
		const vf inv_p00 = spu_splats(1.0f / p->p00);
		const vf z_far = spu_splats(p->z_far);
		const vf zero = spu_splats(0.0f);

		for (row = 0; row < lrows; row++) {
			const uint32_t top = row & ~(BAND_ROWS - 1u);
			const vu *src = in + (half ? 2 * row : row) * (TW / 2);	/* 8 bytes a pixel */
			vu *dst = out + row * ROW_QUADS;
			uint32_t m = 0, g0 = rquads, g1 = 0;
#ifdef NUCLEUS_PROFILE
			uint32_t l0;
#endif

			if (row == top && p->shadow_count) {
				STAT(l0 = spu_readch(SPU_RdDec));
				band_shadows(p, lights, kept, top, lrows, x0, y0, in);
				STAT(shadow_ticks += l0 - spu_readch(SPU_RdDec));
			}
			STAT(l0 = spu_readch(SPU_RdDec));

			/* the lights reaching the row, and the quad columns they span, in whole groups */
			{
				const vu vrow = spu_splats(row), vrow1 = spu_splats(row + 1);
				vu vg0 = spu_splats(rquads), vg1 = spu_splats(0u);
				for (k = 0; k < kept; k += 4) {
					const uint32_t v = k / 4;
					const vu in = spu_andc(spu_cmpgt(vrow1, range_r0[v]), spu_cmpgt(vrow, range_r1[v]));
					const vu c0 = spu_sel(spu_splats(255u), range_q0[v], in);
					const vu c1 = spu_and(range_q1[v], in);
					const uint32_t bits = spu_extract(spu_gather(in), 0);	/* bit 3: lane 0 */
					vg0 = spu_sel(vg0, c0, spu_cmpgt(vg0, c0));
					vg1 = spu_sel(vg1, c1, spu_cmpgt(c1, vg1));
					if (bits) {
						if (bits & 8) row_list[m++] = (uint16_t)k;
						if (bits & 4) row_list[m++] = (uint16_t)(k + 1);
						if (bits & 2) row_list[m++] = (uint16_t)(k + 2);
						if (bits & 1) row_list[m++] = (uint16_t)(k + 3);
					}
				}
				for (k = 0; k < 4; k++) {
					const uint32_t a = spu_extract(vg0, k), b = spu_extract(vg1, k);
					g0 = a < g0 ? a : g0;
					g1 = b > g1 ? b : g1;
				}
			}
			STAT(list_ticks += l0 - spu_readch(SPU_RdDec));
			if (half)
				half_lit[row] = m != 0;
			if (!m) {
				if (half)
					for (q = 0; q < HALF_QUADS; q++)
						half_samples[row][q].r = half_samples[row][q].g = half_samples[row][q].b =
							half_samples[row][q].a = zero;
				else
					for (q = 0; q < ROW_QUADS; q++)
						dst[q] = spu_splats(0u);
				continue;
			}
			g0 &= ~(GROUP - 1);
			g1 = (g1 | (GROUP - 1)) + 1;
			STAT(quad_setups += g1 - g0);

			{
#ifdef NUCLEUS_PROFILE
				const uint32_t r0 = spu_readch(SPU_RdDec);
#endif
				const float ndc_y = 1.0f - 2.0f * (y0 + (half ? 2 * row : row) + 0.5f) / p->height;
				const vf view_y = spu_splats(ndc_y / p->p11);
				const float px_quad = half ? 8.0f : 4.0f;	/* pixels a quad spans */
				const vf step = spu_mul(spu_splats(px_quad), ndc_scale);
				vf ndc_x = spu_madd(spu_add(spu_splats((float)x0 + g0 * px_quad), lane), ndc_scale, spu_splats(-1.0f));
				const int decoded = p->shadow_count && row - top >= band_r0 && row - top <= band_r1;
				/* the shadows have decoded them */
				for (q = decoded ? g0 : g1; q < g1; q += GROUP) {
					const vu *s = src + (half ? 4 : 2) * q;
					vu lo[GROUP], hi[GROUP];
					uint32_t j;
#pragma GCC unroll 4
					for (j = 0; j < GROUP; j++) {
						if (half) {
							half_quad_in(s + 4 * j, &lo[j], &hi[j]);
						} else {
							lo[j] = s[2 * j];
							hi[j] = s[2 * j + 1];
						}
					}
#pragma GCC unroll 4
					for (j = 0; j < GROUP; j++) {
						surface_quad(&row_quads[q + j], &surfaces[row - top][q + j]);
						quad_view(&row_quads[q + j], lo[j], hi[j]);
						row_none[q + j] = spu_cmpgt(depth_bits(lo[j], hi[j]), spu_splats(H_NONE - 1));
						row_sums[q + j].r = row_sums[q + j].g = row_sums[q + j].b = row_sums[q + j].a = zero;
					}
				}
				/* GROUP quads at a time (g0, g1 are whole groups), written out: independent chains */
				for (q = decoded ? g1 : g0; q < g1; q += GROUP, ndc_x = spu_madd(spu_splats((float)GROUP), step, ndc_x)) {
					vu lo[GROUP], hi[GROUP];
					uint32_t j;
					if (half) {
						const vu *s = src + 4 * q;
						half_quad_in(s, &lo[0], &hi[0]);
						half_quad_in(s + 4, &lo[1], &hi[1]);
						half_quad_in(s + 8, &lo[2], &hi[2]);
						half_quad_in(s + 12, &lo[3], &hi[3]);
					} else {
						const vu *s = src + 2 * q;
						lo[0] = s[0]; hi[0] = s[1];
						lo[1] = s[2]; hi[1] = s[3];
						lo[2] = s[4]; hi[2] = s[5];
						lo[3] = s[6]; hi[3] = s[7];
					}
					row_none[q] = quad_setup(&row_quads[q], lo[0], hi[0], ndc_x, view_y, z_far, inv_p00);
					row_none[q + 1] = quad_setup(&row_quads[q + 1], lo[1], hi[1], spu_add(ndc_x, step), view_y, z_far,
												 inv_p00);
					row_none[q + 2] = quad_setup(&row_quads[q + 2], lo[2], hi[2], spu_madd(spu_splats(2.0f), step, ndc_x),
												 view_y, z_far, inv_p00);
					row_none[q + 3] = quad_setup(&row_quads[q + 3], lo[3], hi[3], spu_madd(spu_splats(3.0f), step, ndc_x),
												 view_y, z_far, inv_p00);
					for (j = 0; j < GROUP; j++)
						row_sums[q + j].r = row_sums[q + j].g = row_sums[q + j].b = row_sums[q + j].a = zero;
				}
				STAT(row_ticks += r0 - spu_readch(SPU_RdDec));
			}

			/* each light over its quads; spot lights through their own copy of the loop */
			for (k = 0; k < m; k++) {
				const uint32_t li = row_list[k];
				const LightV *l = tile_light(lights, li);
				if (tile_spot[li] > 1)
					light_groups(l, light_q0[li], light_q1[li], 1, shadow_mask[tile_spot[li] - 2][row - top]);
				else if (tile_spot[li])
					light_groups(l, light_q0[li], light_q1[li], 1, 0);
				else
					light_groups(l, light_q0[li], light_q1[li], 0, 0);
			}

			if (half) {
				/* kept for half_fill, without the light where there is no surface */
				for (q = 0; q < HALF_QUADS; q++) {
					HalfSample *h = &half_samples[row][q];
					if (q < g0 || q >= g1) {
						h->r = h->g = h->b = h->a = zero;
					} else {
						const vu none = row_none[q];
						h->r = (vf)spu_andc((vu)row_sums[q].r, none);
						h->g = (vf)spu_andc((vu)row_sums[q].g, none);
						h->b = (vf)spu_andc((vu)row_sums[q].b, none);
						h->a = (vf)spu_andc((vu)row_sums[q].a, none);
					}
				}
			} else {
#ifdef NUCLEUS_PROFILE
				const uint32_t o0 = spu_readch(SPU_RdDec);
#endif
				for (q = 0; q < g0; q++)
					dst[q] = spu_splats(0u);
				for (q = g0; q < g1; q += GROUP) {	/* whole groups: independent chains */
					dst[q] = quad_out(&row_sums[q], row_none[q]);
					dst[q + 1] = quad_out(&row_sums[q + 1], row_none[q + 1]);
					dst[q + 2] = quad_out(&row_sums[q + 2], row_none[q + 2]);
					dst[q + 3] = quad_out(&row_sums[q + 3], row_none[q + 3]);
				}
				for (q = g1; q < ROW_QUADS; q++)
					dst[q] = spu_splats(0u);
				STAT(out_ticks += o0 - spu_readch(SPU_RdDec));
			}
		}
		if (half) {
#ifdef NUCLEUS_PROFILE
			const uint32_t o0 = spu_readch(SPU_RdDec);
#endif
			half_fill(in, out, rows);
			STAT(out_ticks += o0 - spu_readch(SPU_RdDec));
		}
	}
	STAT(shade_ticks += t1 - spu_readch(SPU_RdDec));
	return kept;
}

/* adds the job's numbers to the counter line atomically (without NUCLEUS_PROFILE only the job
 * count, which tells the last job); returns the jobs finished with this one */
static uint32_t count_job(uint64_t ea, uint32_t tiles, uint32_t tiles_lit, uint32_t tile_lights, uint32_t ticks,
						  uint32_t wait_ticks, uint32_t timeout)
{
	static volatile NucleusLightCounters line;
	uint32_t landed;

	do {
		mfc_getllar(&line, ea, 0, 0);
		mfc_read_atomic_status();
		landed = line.landed + tiles;
		line.landed = landed;
#ifdef NUCLEUS_PROFILE
		line.jobs += 1;
		line.tiles_lit += tiles_lit;
		line.tile_lights += tile_lights;
		line.spu_ticks += ticks;
		line.wait_ticks += wait_ticks;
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
		line.groups_tested += groups_tested;
		line.px_window += spu_extract(px_window, 0) + spu_extract(px_window, 1) + spu_extract(px_window, 2) +
						  spu_extract(px_window, 3);
		line.px_facing += spu_extract(px_facing, 0) + spu_extract(px_facing, 1) + spu_extract(px_facing, 2) +
						  spu_extract(px_facing, 3);
		line.out_ticks += out_ticks;
		line.list_ticks += list_ticks;
		line.shadow_ticks += shadow_ticks;
		line.shadow_bytes += shadow_bytes;
		line.shadow_spans += shadow_spans;
		line.shadow_skips += shadow_skips;
#else
		(void)tiles_lit;
		(void)tile_lights;
		(void)ticks;
		(void)wait_ticks;
		(void)timeout;
#endif
		mfc_putllc(&line, ea, 0, 0);
	} while (mfc_read_atomic_status() & MFC_PUTLLC_STATUS);
	return landed;
}

#define TAKE	2		/* tiles a job takes at a time: neighbours, and half as many atomic operations */

static uint32_t take_next, take_end;

/* the next tile for this job of those its part's jobs share: false when none is left */
static int take_tile(const NucleusLightParams *p, uint32_t *x0, uint32_t *y0, uint32_t *rows)
{
	if (take_next == take_end) {
		const uint32_t first = nucleus_atomic_add(p->counters_ea + offsetof(NucleusLightCounters, taken) + 4 * p->part, TAKE);
		if (first >= p->tile_count)
			return 0;
		take_next = first;
		take_end = first + TAKE < p->tile_count ? first + TAKE : p->tile_count;
	}
	tile_rect(p, p->first_tile + take_next++, x0, y0, rows);
	return 1;
}

void marsJobMain(const marsJobEnv *env, const marsJob *job)
{
	const NucleusLightParams *p = MARS_JOB_USER_DATA(job);
	const NucleusLight *lights = env->in;
	vu *scratch = env->scratch;
	vu *in[2] = { scratch, scratch + 2 * TILE_QUADS };
	vu *out[2] = { scratch + 4 * TILE_QUADS, scratch + 5 * TILE_QUADS };
	const uint32_t max_polls = p->max_polls ? p->max_polls : 1000000;
	uint32_t label, wait_start, start, i, x0 = 0, y0 = 0, rows = 0, nx0 = 0, ny0 = 0, nrows = 0;
	int more;
	uint32_t tiles_lit = 0, tile_lights = 0, timeout = 0;

	/* the GPU has copied the frame's G-buffer: without a label, a barrier has seen to it */
	wait_start = spu_readch(SPU_RdDec);
	if (p->ready_label_ea && !nucleus_wait_label(p->ready_label_ea, p->value, max_polls, &label))
		timeout = 1;
	start = spu_readch(SPU_RdDec);
	tiles_surface = culled_depth = culled_side = d_max = setup_ticks = shade_ticks = quad_setups = quad_lights = row_ticks = 0;
	groups_tested = out_ticks = list_ticks = shadow_ticks = shadow_bytes = shadow_spans = shadow_skips = 0;
	px_window = px_facing = spu_splats(0u);
	d_min = 0xffffffffu;

	take_next = take_end = 0;
	more = take_tile(p, &x0, &y0, &rows);
	if (more)
		dma_tile(p->packed_ea, p->packed_pitch, 8, x0, y0, rows, in_list[0], in[0], TAG_IN, 0);

	for (i = 0; more && i < p->light_count; i += 4) {
		const vf w = { lights[i].position[3], lights[i + 1 < p->light_count ? i + 1 : i].position[3],
					   lights[i + 2 < p->light_count ? i + 2 : i].position[3],
					   lights[i + 3 < p->light_count ? i + 3 : i].position[3] };
		const vf r = rsqrt4(w);
		uint32_t k;
		for (k = 0; k < 4 && i + k < p->light_count; k++)
			radius[i + k] = spu_extract(r, k);
		for (k = 0; k < 4; k++) {
			/* padding: behind the eye, no radius */
			const int real = i + k < p->light_count;
			soa_x[i / 4] = spu_insert(real ? lights[i + k].position[0] : 0.0f, soa_x[i / 4], k);
			soa_y[i / 4] = spu_insert(real ? lights[i + k].position[1] : 0.0f, soa_y[i / 4], k);
			soa_z[i / 4] = spu_insert(real ? lights[i + k].position[2] : 1e30f, soa_z[i / 4], k);
			soa_r[i / 4] = spu_insert(real ? spu_extract(r, k) : 0.0f, soa_r[i / 4], k);
		}
	}

	/* tile i lit in buffer i & 1 while tile i + 1 comes in; its output goes out meanwhile */
	for (i = 0; more; i++) {
		const uint32_t b = i & 1;
		uint32_t n;

		more = take_tile(p, &nx0, &ny0, &nrows);
		if (more)
			dma_tile(p->packed_ea, p->packed_pitch, 8, nx0, ny0, nrows, in_list[b ^ 1], in[b ^ 1], TAG_IN + (b ^ 1), 0);
		wait_tags((1 << (TAG_IN + b)) | (1 << (TAG_OUT + b)));
		n = shade_tile(p, lights, x0, y0, rows, in[b], out[b]);
		if (n)
			STAT(tiles_lit++; tile_lights += n);
		if (tile_surface)
			dma_tile(p->light_ea, p->pitch, 4, x0, y0, rows, out_list[b], out[b], TAG_OUT + b, 1);
		x0 = nx0;
		y0 = ny0;
		rows = nrows;
	}

	/* the tiles have landed before they count; the job finishing the frame tells the GPU */
	wait_tags((1 << TAG_OUT) | (1 << (TAG_OUT + 1)));
	mfc_sync(TAG_OUT);
	wait_tags(1 << TAG_OUT);
	if (count_job(p->counters_ea, i, tiles_lit, tile_lights, start - spu_readch(SPU_RdDec), wait_start - start,
				  timeout) == p->total && i)
		nucleus_write_label(p->done_label_ea, p->value);
	if (timeout)
		marsJobFail(env, NUCLEUS_LIGHT_TIMEOUT);
}

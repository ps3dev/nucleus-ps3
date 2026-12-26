#ifndef NUCLEUS_LIGHT_PARAMS_H
#define NUCLEUS_LIGHT_PARAMS_H

/*
 * The light job (BuiltinJobs::Id::Light), shared by the PPU and the SPU: point and spot lights
 * of deferred lighting on the SPUs (LightingMode::DeferredSpu). The jobs share
 * out a run of screen tiles: each takes the next ones, by a counter, until none is left. There are
 * more of them than SPUs: an SPU takes a few jobs from the queue at once and keeps them, and every
 * SPU should find one. Those that find no tile left end at once.
 *
 * The frame's packed G-buffer (shaders/nucleus_gbuffer_packed.cgh) lies in main memory, where the
 * RSX copies it; the job writes the light buffer next to it, in the format of the GPU's light pass
 * (shaders/nucleus_deferred_light.fcg):
 *   0xAARRGGBB: rgb = diffuse light / 2, a = specular intensity / 2 (the light's mean colour)
 *
 * Per tile of NUCLEUS_LIGHT_TILE_W x NUCLEUS_LIGHT_TILE_H pixels (fewer rows at the bottom): the
 * tile's nearest and farthest surface, the lights whose sphere reaches the tile's part of the view
 * frustum between them, then 4 pixels at a time, the same light model as the GPU.
 *
 * The jobs start once the GPU wrote value to ready_label_ea (once the G-buffer copy landed): a
 * label job waits for it, on one SPU, and a barrier holds these back until it finished, off their
 * SPUs. With ready_label_ea set, each job waits for the label itself instead. A job adds its tiles
 * to the counter line's landed once they are, and the job that brings it to total writes value to
 * done_label_ea, which the GPU waits for: not for jobs an SPU still keeps, with no tile. A job that
 * gives up waiting still lights its tiles (from whatever the buffer holds), so the GPU never
 * stalls, and fails with NUCLEUS_LIGHT_TIMEOUT.
 *
 * Input: light_count NucleusLight back to back (none when 0), at most NUCLEUS_LIGHT_MAX, then
 * shadow_count NucleusSpotShadow: the first lights' shadow maps, in the lights' order.
 * Scratch: NUCLEUS_LIGHT_SCRATCH bytes (two tiles in, 8 bytes a pixel; two out, 4 bytes a pixel).
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NUCLEUS_LIGHT_TILE_W	64
#define NUCLEUS_LIGHT_TILE_H	32
#define NUCLEUS_LIGHT_MAX		256
#define NUCLEUS_LIGHT_SHADOWS	8		/* shadowed spot lights at most */
#define NUCLEUS_LIGHT_SCRATCH	(2 * NUCLEUS_LIGHT_TILE_W * NUCLEUS_LIGHT_TILE_H * (8 + 4))

#define NUCLEUS_LIGHT_TIMEOUT	0x4c54	/* marsJobFail error of a job that gave up waiting */

/* a point or spot light in view space: 48 bytes */
typedef struct NucleusLight {
	float position[4];	/* xyz, w = 1 / range^2 */
	float color[4];		/* rgb = colour * intensity / 2 (the light buffer holds half), w = their mean */
	float spot[4];		/* the cone: xyz = direction * a, w = b, factor saturate(b - l . xyz)^2 (l: unit
						   vector to the light); (0, 0, 0, 1): a point light */
} NucleusLight;

/* a spot light's shadow map, in the texels of the map all of them share (map_ea): 80 bytes. A pixel
 * at view position q, moved along its normal by offset times its distance to the light, takes the
 * 4 texels around (x, y) = (rows[0] . q, rows[1] . q) / rows[3] . q, half a texel taken off, and
 * compares them with the depth rows[2] . q / rows[3] . q. */
typedef struct NucleusSpotShadow {
	float rows[4][4];
	float offset;
	float x0, x1, y1;		/* x lies in x0..x1 and y in 0..y1, their neighbours + 1 included in the map */
} NucleusSpotShadow;

/* the counter line the jobs add to (128 bytes, main memory, zeroed by the PPU per frame) */
typedef struct NucleusLightCounters {
	uint32_t jobs;			/* jobs finished */
	uint32_t tiles_lit;		/* tiles with a surface and at least one light */
	uint32_t tile_lights;	/* lights summed over those tiles */
	uint32_t spu_ticks;		/* SPU time of the jobs (decrementer ticks, 79.8 MHz), waits excluded */
	uint32_t wait_ticks;	/* SPU time the jobs waited for the ready label */
	uint32_t timeouts;		/* jobs that gave up waiting */
	uint32_t tiles_surface;	/* tiles with a surface */
	uint32_t d_min, d_max;	/* depth / zFar's smallest and largest over the surfaces, as half bits (d_min + 1; 0: unset) */
	uint32_t culled_depth;	/* lights culled for tiles with a surface: by its depth range */
	uint32_t culled_side;	/* ... by its sides */
	uint32_t setup_ticks;	/* of spu_ticks: tiles' depth range, culling, light setup */
	uint32_t shade_ticks;	/* ... the pixel loops */
	uint32_t quad_setups;	/* quads (4 pixels) unpacked for lighting */
	uint32_t quad_lights;	/* quads lit by a light */
	uint32_t row_ticks;		/* of shade_ticks: unpacking the rows */
	uint32_t groups_tested;	/* groups of quads tested against a light's range */
	uint32_t px_window;		/* of the lit groups' pixels: those inside the light's range */
	uint32_t px_facing;		/* ... and facing it */
	uint32_t out_ticks;		/* of shade_ticks: writing the rows out */
	uint32_t list_ticks;	/* of shade_ticks: the rows' light lists */
	uint32_t ao_ticks;		/* SPU time of the AO jobs (NucleusAoParams), waits excluded */
	uint32_t ao_jobs;		/* AO jobs finished */
	uint32_t shadow_ticks;	/* of shade_ticks: the spot lights' shadows */
	uint32_t shadow_bytes;	/* loaded of their maps */
	uint32_t shadow_spans;	/* half tiles whose part of a map was loaded by row spans */
	uint32_t shadow_skips;	/* ... leaving out rows */
	uint32_t taken[2];		/* tiles the jobs have taken: of each part (NucleusLightParams::part) */
	uint32_t landed;		/* tiles and AO jobs whose output has landed */
	uint32_t pad[2];
} __attribute__((aligned(128))) NucleusLightCounters;

typedef struct NucleusLightParams {
	uint64_t packed_ea;			/* the packed G-buffer: width x height, packed_pitch bytes per row */
	uint64_t light_ea;			/* the light buffer: the same size, pitch bytes per row */
	uint64_t ready_label_ea;	/* written value by the GPU; 0: the job need not wait for it */
	uint64_t done_label_ea;		/* written value by the job that finishes the frame */
	uint64_t counters_ea;		/* NucleusLightCounters */
	uint32_t value;				/* the frame's label value */
	uint32_t total;				/* the frame's tiles and AO jobs: landed's end */
	uint32_t pitch;				/* the light buffer's, a multiple of 128 */
	uint32_t max_polls;			/* of the ready label, about two microseconds each */
	uint16_t width, height;		/* width a multiple of NUCLEUS_LIGHT_TILE_W */
	uint16_t tiles_x;			/* tiles per row */
	uint16_t first_tile;		/* the tiles, row-major, the jobs of a part share out among them */
	uint16_t tile_count;
	uint16_t light_count;
	float p00, p11;				/* the projection's scale: ndc = view xy * (p00, p11) / distance */
	float z_far;				/* the packed depth's scale (view depth / z_far) */
	uint32_t packed_pitch;		/* the packed G-buffer's, a multiple of 128 */
	uint32_t half_res;			/* nonzero: light one pixel of each 2 x 2 (its top left) and fill the
								   others from those around, weighted by depth (see light.c) */
	uint64_t map_ea;			/* the shadow maps: depth in the top 24 bits of a word, map_pitch bytes a row */
	uint32_t map_pitch;			/* a multiple of 16 */
	uint32_t shadow_count;		/* the first lights that have one, at most NUCLEUS_LIGHT_SHADOWS */
	uint32_t part;				/* 0 or 1: whose NucleusLightCounters::taken the jobs count on */
} NucleusLightParams;

/*
 * The AO job (BuiltinJobs::Id::Ao): ambient occlusion of a band of rows at half resolution, from
 * the same packed G-buffer, into the AO buffer (half the width and height, 0xAARRGGBB, the GPU
 * filters it): r and b the occlusion's complement (255 open), for the ambient light; g the
 * same, weakened by direct (1 - direct * (1 - ao)), for the point and spot lights; a 255. A half-resolution pixel
 * takes the G-buffer's pixel at twice its coordinates.
 *
 * Per pixel: 12 samples around it in a disk of radius world units (as the pixel's view depth
 * makes it in pixels, the quad's nearest pixel deciding for its 4, at most NUCLEUS_AO_MARGIN
 * half-resolution pixels), the pattern turned by row in 4 steps of 90 degrees. A sample occludes
 * by how far above the pixel's surface it lies, seen from the pixel (the cosine to the normal,
 * less bias), fading out to zero at radius: ao = 1 - strength * the mean. Then blurred, 5 x 5
 * taps (the outer ones at half weight: the 4 turns average out), a neighbour weighing less as
 * its depth differs from the pixel's (nothing from 1/8 of it): the job shades NUCLEUS_AO_BLUR
 * rows beyond its band on each side for that.
 *
 * Synchronized as the light job, on the same labels and counter line: the frame's light jobs
 * and AO jobs together make NucleusLightParams::jobs and NucleusAoParams::jobs.
 *
 * Scratch: NUCLEUS_AO_SCRATCH(width, rows) bytes. No input.
 */

#define NUCLEUS_AO_MARGIN	12		/* rows and columns around a band its samples reach (half resolution) */
#define NUCLEUS_AO_PAD		16		/* floats padding each depth row on both sides (>= the margin) */
#define NUCLEUS_AO_BLUR		2		/* rows and columns the blur reaches on each side */
/* the depth rows (band, blur and sample margins, float), the band's and the blur's normals (2
 * halves), two G-buffer rows in, two AO rows out, an AO row and 2 * blur + 1 blurred ones (float,
 * 4 padding each side) */
#define NUCLEUS_AO_SCRATCH(width, rows) \
	(((rows) + 2 * (NUCLEUS_AO_MARGIN + NUCLEUS_AO_BLUR)) * ((width) / 2 + 2 * NUCLEUS_AO_PAD) * 4 + \
	 ((rows) + 2 * NUCLEUS_AO_BLUR) * ((width) / 2) * 4 + 2 * (width) * 8 + 2 * ((width) / 2) * 4 + \
	 (2 + 2 * NUCLEUS_AO_BLUR) * ((width) / 2 + 8) * 4)

typedef struct NucleusAoParams {
	uint64_t packed_ea;			/* the packed G-buffer (NucleusLightParams) */
	uint64_t ao_ea;				/* the AO buffer: width / 2 x height / 2, ao_pitch bytes per row */
	uint64_t ready_label_ea;	/* as NucleusLightParams */
	uint64_t done_label_ea;
	uint64_t counters_ea;
	uint32_t value;
	uint32_t total;
	uint32_t max_polls;
	uint32_t packed_pitch;
	uint32_t ao_pitch;			/* a multiple of 16 */
	uint16_t width, height;		/* the G-buffer's; width a multiple of 32 */
	uint16_t first_row;			/* the band: half-resolution rows */
	uint16_t rows;
	float p00, p11, z_far;		/* as NucleusLightParams */
	float radius;				/* view units */
	float strength;
	float bias;					/* of the cosine */
	float direct;				/* how much of it the point and spot lights get, 0 to 1 */
} NucleusAoParams;

#ifdef __cplusplus
}
#endif

#endif

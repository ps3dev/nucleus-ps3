#ifndef NUCLEUS_LIGHT_PARAMS_H
#define NUCLEUS_LIGHT_PARAMS_H

/*
 * The light job (BuiltinJobs::Id::Light), shared by the PPU and the SPU: point and spot lights
 * of deferred lighting on the SPUs (LightingMode::DeferredSpu), for a run of screen tiles.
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
 * Synchronized without barriers: each job first waits until the GPU wrote value to ready_label_ea
 * (once the G-buffer copy landed); after its tiles landed it adds to the counter line, and the job
 * that brings the count to jobs writes value to done_label_ea, which the GPU waits for. A job that
 * gives up waiting still lights its tiles (from whatever the buffer holds), so the GPU never
 * stalls, and fails with NUCLEUS_LIGHT_TIMEOUT.
 *
 * Input: light_count NucleusLight back to back (none when 0), at most NUCLEUS_LIGHT_MAX.
 * Scratch: NUCLEUS_LIGHT_SCRATCH bytes (two tiles in, 8 bytes a pixel; two out, 4 bytes a pixel).
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NUCLEUS_LIGHT_TILE_W	64
#define NUCLEUS_LIGHT_TILE_H	32
#define NUCLEUS_LIGHT_MAX		256
#define NUCLEUS_LIGHT_SCRATCH	(2 * NUCLEUS_LIGHT_TILE_W * NUCLEUS_LIGHT_TILE_H * (8 + 4))

#define NUCLEUS_LIGHT_TIMEOUT	0x4c54	/* marsJobFail error of a job that gave up waiting */

/* a point or spot light in view space: 48 bytes */
typedef struct NucleusLight {
	float position[4];	/* xyz, w = 1 / range^2 */
	float color[4];		/* rgb = colour * intensity / 2 (the light buffer holds half), w = their mean */
	float spot[4];		/* the cone: xyz = direction * a, w = b, factor saturate(b - l . xyz)^2 (l: unit
						   vector to the light); (0, 0, 0, 1): a point light */
} NucleusLight;

/* the counter line the jobs add to (128 bytes, main memory, zeroed by the PPU per frame) */
typedef struct NucleusLightCounters {
	uint32_t jobs;			/* jobs finished */
	uint32_t tiles_lit;		/* tiles with a surface and at least one light */
	uint32_t tile_lights;	/* lights summed over those tiles */
	uint32_t spu_ticks;		/* SPU time of the jobs (decrementer ticks, 79.8 MHz), waits excluded */
	uint32_t wait_polls;	/* polls of the ready label, summed */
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
	uint32_t pad[11];
} __attribute__((aligned(128))) NucleusLightCounters;

typedef struct NucleusLightParams {
	uint64_t packed_ea;			/* the packed G-buffer: width x height, packed_pitch bytes per row */
	uint64_t light_ea;			/* the light buffer: the same size, pitch bytes per row */
	uint64_t ready_label_ea;	/* written value by the GPU */
	uint64_t done_label_ea;		/* written value by the job that finishes the frame */
	uint64_t counters_ea;		/* NucleusLightCounters */
	uint32_t value;				/* the frame's label value */
	uint32_t jobs;				/* the frame's jobs */
	uint32_t pitch;				/* the light buffer's, a multiple of 128 */
	uint32_t max_polls;			/* of the ready label, about a microsecond each */
	uint16_t width, height;		/* width a multiple of NUCLEUS_LIGHT_TILE_W */
	uint16_t tiles_x;			/* tiles per row */
	uint16_t first_tile;		/* row-major */
	uint16_t tile_count;
	uint16_t light_count;
	float p00, p11;				/* the projection's scale: ndc = view xy * (p00, p11) / distance */
	float z_far;				/* the packed depth's scale (view depth / z_far) */
	uint32_t packed_pitch;		/* the packed G-buffer's, a multiple of 128 */
} NucleusLightParams;

#ifdef __cplusplus
}
#endif

#endif

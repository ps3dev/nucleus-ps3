// The game's textures and sounds, all made in code.
#pragma once

#include <nucleus/audio.hpp>
#include <nucleus/height_field.hpp>
#include <nucleus/texture.hpp>

namespace crates {

using namespace nucleus;

// A ground texture that repeats: two colours mixed by coarse and fine noise.
Result createGround(Texture &texture, const Color &a, const Color &b, f32 fine);
// Which ground lies where: sand on the level places, rock on the slopes, earth in the grass.
Result createWeights(Texture &texture, const HeightField &field);
Result createCrateSide(Texture &texture);	// planks in a frame
Result createStone(Texture &texture);		// blocks, for the platforms

Result createThud(Sound &sound);	// something heavy on the ground
Result createKnock(Sound &sound);	// wood on wood
Result createThrow(Sound &sound);
Result createStep(Sound &sound);
Result createTune(Sound &sound, bool won);

} // namespace crates

// The game's textures and sounds, all made in code.
#pragma once

#include <nucleus/audio.hpp>
#include <nucleus/texture.hpp>

namespace lamplighter {

using namespace nucleus;

Result createCobbles(Texture &texture);
Result createBlocks(Texture &texture);
Result createPlaster(Texture &texture);
Result createTiles(Texture &texture);	// a roof's
Result createWood(Texture &texture);
Result createStep(Sound &sound);
Result createLanding(Sound &sound);
Result createAlarm(Sound &sound);	// a guard has seen the player
Result createCaught(Sound &sound);

} // namespace lamplighter

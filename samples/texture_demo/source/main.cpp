// texture_demo — texture tests on real hardware.
//   A row of six panels, left to right:
//     1  checker, swizzled, mip levels         4  mip level test 256 x 256, swizzled
//     2  checker, linear, one level            5  mip level test 200 x 120, linear
//     3  checker, linear, mip levels           6  grid 200 x 120, linear, mip levels,
//                                                 tiled 2 x 2 (repeat on a linear texture)
//   Above them four decoded images (data/, linked in with bin2o):
//     7  emblem.png 240 x 160 RGBA as is: the transparent area shows its stored colour, magenta
//     8  emblem.png blended over a checker on the CPU (soft edge, half-transparent green bar)
//     9  badge.png 128 x 96 palette with a transparent entry (tRNS), blended over a checker
//    10  tiles.jpg 256 x 256, read from data/ next to the program (embedded copy when that fails)
//   On top six compressed ones (4x4 blocks, decoded by the texture unit):
//    11  mip level test 256 x 256, DXT1, swizzled   14  emblem.png, DXT5, as is
//    12  mip level test 200 x 120, DXT1, linear     15  emblem.png, DXT5, alpha blended
//    13  tiles.jpg, DXT1                            16  data/badge_dxt3.dds (ddsconv.py --format
//                                                       dxt3 data/badge.png), alpha tested
//   11-15 are compressed by the PPU as they are created (TextureOptions::compression).
//   The mip level test panels have one solid colour per level (red, orange, yellow, green,
//   cyan, blue, purple, magenta, white): fly away and they should step through the colours.
//   The floor is a tiled checker (Cross: mip level test texture) for filtering at grazing angles.
//
//   Left stick: move   Right stick: look   L1 / R1: roll   L2 / R2: down / up   L3: boost
//   R3: reset camera   Cross: floor texture   Circle: filter   Square: anisotropy   Start: quit
//   Triangle: the mip level test panels repeat their texture 1, 48 or 160 times, which shows
//   the smallest levels up close (48: magenta and white, 160: white)
//   Select: screenshot to /host_root/tmp/nucleus-tex-<n>.ppm (make PROFILE=1)
//   --shots: takes a screenshot at each repeat by itself at the start (for checking from the host)
//   D-pad up: present mode (fifo: every frame at 60 Hz / latest: uncapped, for measuring)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <sys/process.h>

#include <nucleus/nucleus.hpp>

#include "badge_dxt3_dds.h"
#include "badge_png.h"
#include "emblem_png.h"
#include "tiles_jpg.h"

SYS_PROCESS_PARAM(1001, 0x100000);

namespace {

using namespace nucleus;

enum TextureId {
	TexCheckerSwizzled,
	TexCheckerLinear,
	TexCheckerLinearMips,
	TexMipTestSwizzled,
	TexMipTestLinear,
	TexGrid,
	TexEmblem,
	TexEmblemBlended,
	TexBadgeBlended,
	TexTiles,
	TexMipTestDxt,
	TexMipTestDxtLinear,
	TexTilesDxt,
	TexEmblemDxt,
	TexEmblemDxtBlended,
	TexBadgeDds,
	TexFloorChecker,
	TexFloorMipTest,
	TexCount,
};
constexpr u32 kPanels = 16;
constexpr u32 kRowPanels = 6;	// panels 1-6 in the lower row, 7-10 above, 11-16 on top
constexpr u32 kMiddlePanels = 4;

const char *filterName(TextureFilter f)
{
	switch (f) {
	case TextureFilter::Nearest:	return "nearest";
	case TextureFilter::Bilinear:	return "bilinear";
	case TextureFilter::Trilinear:	return "trilinear";
	}
	return "?";
}

// Path of a file next to the program, from argv[0]. Under ps3run argv[0] is
// "/app_home/<host path of the .self>" with the host's separators; installed, it is e.g.
// "/dev_hdd0/game/<id>/USRDIR/EBOOT.BIN". Empty when argv[0] has no directory part.
void siblingPath(char *out, size_t outSize, const char *argv0, const char *relative)
{
	out[0] = '\0';
	if (!argv0)
		return;
	const char *slash = strrchr(argv0, '/');
	const char *backslash = strrchr(argv0, '\\');
	const char *sep = backslash > slash ? backslash : slash;
	if (!sep)
		return;
	const int dirLength = static_cast<int>(sep - argv0) + 1;
	snprintf(out, outSize, "%.*s", dirLength, argv0);
	for (const char *c = relative; *c && strlen(out) + 1 < outSize; ++c) {
		const size_t n = strlen(out);
		out[n] = *c == '/' ? *sep : *c;
		out[n + 1] = '\0';
	}
}

class TextureDemo : public Application {
public:
	explicit TextureDemo(const char *argv0, bool shots) : autoShots_(shots)
	{
		siblingPath(tilesPath_, sizeof(tilesPath_), argv0, "data/tiles.jpg");
	}

protected:
	Result onInit() override
	{
		renderer().setClearColor(0.1f, 0.1f, 0.14f);

		Result r = BuiltinShaders::load(unlit_, BuiltinShaders::Id::Unlit);
		if (ok(r)) r = Primitives::createPlane(panelMesh_, 2.0f, 2.0f);
		if (ok(r)) r = Primitives::createPlane(floorMesh_, 80.0f, 80.0f);
		if (ok(r)) r = createTextures();
		if (ok(r)) r = scene_.init(64, 64);
		if (!ok(r))
			return r;

		for (u32 i = 0; i < kPanels; ++i) {
			panelMat_[i].shader = &unlit_;
			panelMat_[i].diffuseMap = &textures_[i];
			SceneNode *n = scene_.createNode();
			if (!n)
				return Result::ErrOutOfMemory;
			// The plane faces +Y; turned about X it faces +Z, towards the start position.
			if (i < kRowPanels)
				n->setPosition(Vector3((static_cast<f32>(i) - 2.5f) * 2.4f, 1.2f, 0.0f));
			else if (i < kRowPanels + kMiddlePanels)
				n->setPosition(Vector3((static_cast<f32>(i - kRowPanels) - 1.5f) * 2.4f, 3.6f, 0.0f));
			else
				n->setPosition(
					Vector3((static_cast<f32>(i - kRowPanels - kMiddlePanels) - 2.5f) * 2.4f, 6.0f, 0.0f));
			n->setRotation(Quat::rotationX(degToRad(90.0f)));
			n->setRenderable(&panelMesh_, &panelMat_[i]);
		}
		panelMat_[TexGrid].uvTransform = Vector4(2.0f, 2.0f, 0.0f, 0.0f);
		panelMat_[TexEmblemDxtBlended].blend = BlendMode::AlphaBlend;
		panelMat_[TexBadgeDds].blend = BlendMode::AlphaTest;

		floorMat_.shader = &unlit_;
		floorMat_.diffuseMap = &textures_[TexFloorChecker];
		floorMat_.uvTransform = Vector4(40.0f, 40.0f, 0.0f, 0.0f);
		SceneNode *floor = scene_.createNode();
		if (!floor)
			return Result::ErrOutOfMemory;
		floor->setRenderable(&floorMesh_, &floorMat_);

		camera_.setPerspective(degToRad(60.0f), renderer().aspectRatio(), 0.1f, 200.0f);
		camera_.lookAt(Point3(0.0f, 3.2f, 12.0f), Point3(0.0f, 3.6f, 0.0f));
		fly_.setHome(camera_.position(), camera_.orientation());
		applySampler();

		for (u32 i = 0; i < TexCount; ++i)
			printf("texture %u: %ux%u, %u levels, %s%s, %u bytes\n", i, textures_[i].width(), textures_[i].height(),
				   textures_[i].levels(), textures_[i].swizzled() ? "swizzled" : "linear",
				   textures_[i].compressed() ? ", compressed" : "", textures_[i].sizeInBytes());
		return Result::Ok;
	}

	void onShutdown() override
	{
		scene_.release();
		for (Texture &t : textures_)
			t.release();
		floorMesh_.release();
		panelMesh_.release();
		unlit_.release();
	}

	void onUpdate(f32 dt) override
	{
		Input &in = input();
		if (in.pressed(BtnStart))
			quit();
		++frames_;
		const bool autoShot = autoShots_ && (frames_ == 60 || frames_ == 70 || frames_ == 80);
		if (in.pressed(BtnSelect) || autoShot)
			screenshot();
		const bool autoRepeat = autoShots_ && (frames_ == 62 || frames_ == 72 || frames_ == 82);
		if (in.pressed(BtnTriangle) || autoRepeat) {
			mipRepeat_ = mipRepeat_ == 1.0f ? 48.0f : mipRepeat_ == 48.0f ? 160.0f : 1.0f;
			static const u32 kMipTests[] = {TexMipTestSwizzled, TexMipTestLinear, TexMipTestDxt, TexMipTestDxtLinear};
			for (u32 id : kMipTests)
				panelMat_[id].uvTransform = Vector4(mipRepeat_, mipRepeat_, 0.0f, 0.0f);
		}
		if (in.pressed(BtnCross)) {
			floorMipTest_ = !floorMipTest_;
			floorMat_.diffuseMap = &textures_[floorMipTest_ ? TexFloorMipTest : TexFloorChecker];
		}
		if (in.pressed(BtnCircle)) {
			filter_ = filter_ == TextureFilter::Trilinear ? TextureFilter::Nearest
					  : filter_ == TextureFilter::Nearest ? TextureFilter::Bilinear : TextureFilter::Trilinear;
			applySampler();
		}
		if (in.pressed(BtnUp))
			renderer().setPresentMode(renderer().presentMode() == PresentMode::Fifo ? PresentMode::Latest
																				  : PresentMode::Fifo);
		if (in.pressed(BtnSquare)) {
			anisotropy_ = anisotropy_ == 1 ? 4 : anisotropy_ == 4 ? 16 : 1;
			applySampler();
		}
		fly_.update(in, dt, camera_);
	}

	void onRender(f32) override
	{
		scene_.render(renderer(), camera_);

		DebugText &t = debugText();
		s32 y = 2 * t.lineHeight();
		t.setColor(0.6f, 0.9f, 1.0f);
		y = t.print(0, y, "nucleus texture_demo");
		t.setColor(1.0f, 1.0f, 1.0f);
		y = t.printf(0, y, "filter %s  anisotropy %u  floor %s  texture binds %u", filterName(filter_), anisotropy_,
					 floorMipTest_ ? "mip test" : "checker", renderer().lastFrameStats().textureBinds);
		t.setColor(0.7f, 0.7f, 0.7f);
		y = t.print(0, y, "1 checker swz+mips  2 checker lin  3 checker lin+mips");
		y = t.print(0, y, "4 mip test swz  5 mip test 200x120 lin  6 grid 200x120 lin, 2x2");
		y = t.printf(0, y, "7 png rgba  8 png over checker  9 png palette+trns  10 jpg (%s)",
					 tilesFromFile_ ? "file" : "embedded, file failed");
		y = t.print(0, y, "11 mip test dxt1 swz  12 mip test dxt1 200x120 lin  13 jpg dxt1");
		y = t.print(0, y, "14 png dxt5  15 png dxt5 blended  16 dds dxt3 128x96 alpha tested");
		y = t.printf(0, y, "mip tests repeated %.0f times", mipRepeat_);
		t.print(0, y, "X: floor  O: filter  SQ: aniso  TRI: mip repeat  UP: present mode  SEL: shot  START: quit");
	}

private:
	Result createTextures()
	{
		const Color light(0.9f, 0.9f, 0.85f), dark(0.25f, 0.3f, 0.4f);

		TextureOptions swizzled;	// Auto: swizzled with mip levels for these power-of-two sizes
		TextureOptions linear;
		linear.layout = TextureLayout::Linear;
		linear.mipmaps = false;
		TextureOptions linearMips;
		linearMips.layout = TextureLayout::Linear;

		Result r = Textures::createChecker(textures_[TexCheckerSwizzled], 256, 8, light, dark, swizzled);
		if (ok(r)) r = Textures::createChecker(textures_[TexCheckerLinear], 256, 8, light, dark, linear);
		if (ok(r)) r = Textures::createChecker(textures_[TexCheckerLinearMips], 256, 8, light, dark, linearMips);
		if (ok(r)) r = Textures::createMipLevelTest(textures_[TexMipTestSwizzled], 256, 256);
		if (ok(r)) r = Textures::createMipLevelTest(textures_[TexMipTestLinear], 200, 120);	// Auto: linear
		if (ok(r))
			r = Textures::createGrid(textures_[TexGrid], 200, 120, 20, 3, Color(0.15f, 0.45f, 0.3f),
									 Color(1.0f, 0.95f, 0.6f));
		if (ok(r)) r = createImageTextures();
		if (ok(r)) r = createCompressedTextures();
		if (ok(r)) r = Textures::createChecker(textures_[TexFloorChecker], 256, 2, light, dark, swizzled);
		if (ok(r)) r = Textures::createMipLevelTest(textures_[TexFloorMipTest], 256, 256);
		return r;
	}

	Result createImageTextures()
	{
		Image emblem, badge;
		Result r = emblem.load(emblem_png, emblem_png_size);
		if (ok(r)) r = badge.load(badge_png, badge_png_size);
		if (!ok(r))
			return r;
		printf("emblem.png: %ux%u alpha %d, badge.png: %ux%u alpha %d\n", emblem.width(), emblem.height(),
			   emblem.hasAlpha(), badge.width(), badge.height(), badge.hasAlpha());

		r = textures_[TexEmblem].create(emblem);
		blendOverChecker(emblem);
		blendOverChecker(badge);
		if (ok(r)) r = textures_[TexEmblemBlended].create(emblem);
		if (ok(r)) r = textures_[TexBadgeBlended].create(badge);
		if (!ok(r))
			return r;

		tilesFromFile_ = tilesPath_[0] && ok(Textures::loadFile(textures_[TexTiles], tilesPath_));
		printf("tiles.jpg from %s: %s\n", tilesPath_, tilesFromFile_ ? "ok" : "failed, using the embedded copy");
		if (!tilesFromFile_)
			r = Textures::load(textures_[TexTiles], tiles_jpg, tiles_jpg_size);
		return r;
	}

	Result createCompressedTextures()
	{
		TextureOptions dxt1;
		dxt1.compression = TextureCompression::Dxt1;
		TextureOptions dxt5;
		dxt5.compression = TextureCompression::Dxt5;
		Result r = Textures::createMipLevelTest(textures_[TexMipTestDxt], 256, 256, TextureLayout::Auto, Sampler(),
												TextureCompression::Dxt1);
		if (ok(r))
			r = Textures::createMipLevelTest(textures_[TexMipTestDxtLinear], 200, 120, TextureLayout::Auto, Sampler(),
											 TextureCompression::Dxt1);
		// The PPU's compression time: tiles.jpg loaded twice, once compressed.
		Image tiles;
		if (ok(r)) r = tiles.load(tiles_jpg, tiles_jpg_size);
		const u64 t0 = Clock::now();
		if (ok(r)) r = textures_[TexTilesDxt].create(tiles);
		const u64 t1 = Clock::now();
		if (ok(r)) r = textures_[TexTilesDxt].create(tiles, dxt1);
		const u64 t2 = Clock::now();
		printf("tiles.jpg 256 x 256 with mip levels: Argb8 %.2f ms, Dxt1 %.2f ms\n",
			   Clock::toSeconds(t1 - t0) * 1000.0, Clock::toSeconds(t2 - t1) * 1000.0);
		if (ok(r)) r = Textures::load(textures_[TexEmblemDxt], emblem_png, emblem_png_size, dxt5);
		if (ok(r)) r = Textures::load(textures_[TexEmblemDxtBlended], emblem_png, emblem_png_size, dxt5);
		if (ok(r)) r = Textures::load(textures_[TexBadgeDds], badge_dxt3_dds, badge_dxt3_dds_size);
		return r;
	}

	// The frame on screen to /host_root/tmp/nucleus-tex-<n>.ppm.
	void screenshot()
	{
		Renderer &r = renderer();
		const u32 w = r.width(), h = r.height();
		u8 *pixels = static_cast<u8 *>(malloc(w * h * 3));
		if (!pixels || !r.readFrame(pixels)) {
			printf("screenshot: not in this build (make PROFILE=1)\n");
			free(pixels);
			return;
		}
		char path[64];
		snprintf(path, sizeof(path), "/host_root/tmp/nucleus-tex-%u.ppm", ++shotCount_);
		FILE *f = fopen(path, "wb");
		bool written = f != nullptr;
		if (f) {
			fprintf(f, "P6\n%u %u\n255\n", w, h);
			// In pieces: under ps3run single large writes to the host break off.
			constexpr u32 kPiece = 64 * 1024;
			for (u32 done = 0; done < w * h * 3 && written;) {
				const u32 piece = w * h * 3 - done < kPiece ? w * h * 3 - done : kPiece;
				written = fwrite(pixels + done, 1, piece, f) == piece;
				done += piece;
			}
			written = fclose(f) == 0 && written;
		}
		free(pixels);
		printf("screenshot: %s %s\n", path, written ? "written" : "failed");
	}

	// Replaces every pixel with itself blended over a 16 px grey checker by its alpha.
	static void blendOverChecker(Image &image)
	{
		u32 *p = image.pixels();
		for (u32 y = 0; y < image.height(); ++y) {
			for (u32 x = 0; x < image.width(); ++x, ++p) {
				const u32 bg = ((x >> 4) ^ (y >> 4)) & 1 ? 0x60 : 0xa0;
				const u32 a = *p >> 24;
				u32 out = 0xff000000;
				for (u32 shift = 0; shift < 24; shift += 8) {
					const u32 c = (*p >> shift) & 0xff;
					out |= ((c * a + bg * (255 - a) + 127) / 255) << shift;
				}
				*p = out;
			}
		}
	}

	void applySampler()
	{
		for (Texture &t : textures_) {
			t.sampler().filter = filter_;
			t.sampler().maxAnisotropy = static_cast<u8>(anisotropy_);
		}
	}

	ShaderProgram unlit_;
	Mesh panelMesh_;
	Mesh floorMesh_;
	Texture textures_[TexCount];
	Material panelMat_[kPanels];
	Material floorMat_;
	Scene scene_;
	Camera camera_;
	FlyCameraController fly_;
	TextureFilter filter_ = TextureFilter::Trilinear;
	u32 anisotropy_ = 1;
	bool floorMipTest_ = false;
	bool tilesFromFile_ = false;
	bool autoShots_;
	u32 frames_ = 0;
	f32 mipRepeat_ = 1.0f;
	u32 shotCount_ = 0;
	char tilesPath_[256];
};

} // namespace

int main(int argc, const char **argv)
{
	bool shots = false;
	for (int i = 1; i < argc; ++i)
		shots = shots || strcmp(argv[i], "--shots") == 0;
	TextureDemo demo(argc > 0 ? argv[0] : nullptr, shots);
	return demo.run();
}

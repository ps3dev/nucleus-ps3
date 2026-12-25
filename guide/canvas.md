# On-screen display {#guide_canvas}

Reference: [Canvas](@ref nucleus::Canvas), [Font](@ref nucleus::Font), [TextStyle](@ref nucleus::TextStyle).

A `Canvas` draws text, images and rectangles over the scene: scores, bars, crosshairs, menus.

```cpp
Font font;      font.loadBuiltin();          // in onInit
Canvas canvas;  canvas.init(renderer());

scene.render(renderer(), camera);            // in onRender, the scene first
canvas.rect(canvas.left(), canvas.top(), 200, 12, Color(0, 0, 0, 0.5f));
canvas.rect(canvas.left(), canvas.top(), 200 * health, 12, Colors::Red);
canvas.printf(font, canvas.right(), canvas.top(), 40, { Colors::White, TextAlign::Right, 2 }, "%u", score);
canvas.flush();                              // draws it all
```

- The screen is always 720 units high, and 1280 wide in 16:9 (960 in 4:3), whatever the video mode.
  Count from `left()`, `top()`, `right()` and `bottom()`, which keep 5% off the borders that TVs may
  cut off (`setSafeArea()`), or from the middle, half of `width()` and `height()`.
- Everything is given anew each frame, and what comes later lies on top.
- `text()` takes the top of the first line and returns that of the next. A `TextStyle` has colour,
  alignment and an outline, which keeps text readable over any scene. `Font::width()` measures, for
  boxes around a text.
- Rectangles and text of one font share a draw; each change of texture begins another. Put a
  game's icons into one image and draw parts of it (`uv`).
- After post-processing: `PostProcess` leaves the back buffer bound, so flush after it, and the
  display keeps its colours.
- `init()` takes how many quads fit into a frame, 1024 unless given: a rectangle, an image and a
  letter are one each, a letter with an outline two. What does not fit is not drawn.

## Fonts

A font's texture holds how far each texel is from the letters' outlines, not the letters: the edges
stay sharp however large the text is. The built-in one is DejaVu Sans Bold with ASCII and the
letters of western European languages; it takes 0.85 MB of RSX memory. Programs that use it contain
its shapes, so publish them with its licence, `src/fonts/LICENSE`.

`tools/fontconv.py` (it needs Python with Pillow) converts any TrueType or OpenType font whose licence
allows it:

```
fontconv.py MyFont.ttf data/myfont.nfont
fontconv.py MyFont.ttf data/myfont.nfont --chars texts.txt    # only the characters in that file
```

`Font::loadFile()` loads it. Letters are placed by their widths; pairs are not moved closer together
(no kerning).

`DebugText` stays the quick way to print values while developing: it needs no setup, and has one
small font. [`canvas`](@ref canvas.cpp) is an example, and `samples/crate_game` draws its display so.

# Audio {#guide_audio}

Reference: [Audio](@ref nucleus::Audio), [Sound](@ref nucleus::Sound), [PlayParams](@ref nucleus::PlayParams), [Voice](@ref nucleus::Voice), [Music](@ref nucleus::Music).

`Audio` drives PSL1GHT's libaudiomix: 16 voices, mixed by a short SPU job per 5.3 ms block of
the audio port. It takes an SPU of its own, the sixth beside `SpuJobs`' five. (In the job
queue's MARS context it underran: jobs hold their SPUs, DeferredSpu's light jobs also while
they wait for the GPU, and the mix job missed its turn.)

```cpp
Audio audio;  audio.init();
Sound chime;  chime.loadFile(path);              // WAV (PCM 8/16 bit) or VAG (PS-ADPCM), mono or stereo

audio.play(chime);                               // fire and forget
PlayParams p;
p.loop = true;  p.positional = true;  p.node = lampNode;  p.farDistance = 40.0f;  p.farCutoff = 1500;
Voice hum = audio.play(humSound, p);             // follows the node; setVolume / setPitch / stop(hum)

Music music;  music.open(audio, musicPath);  music.play(1.5f);   // streamed, 1.5 s fade-in

// once a frame
audio.update(camera);                            // the camera is the listener
music.update(dt);
```

- With every voice busy, `play()` takes the voice of the oldest sound of lower or equal
  `PlayParams::priority`, or returns an invalid `Voice`. A `Voice` goes stale when its sound
  ends; calls with a stale one do nothing.
- Positional voices: full volume within `nearDistance`, falling as nearDistance / distance up to
  `farDistance`, with an optional low-pass towards far (`farCutoff`). They are placed in the
  camera's view space, so a sound keeps its side of the screen however the camera turns.
- Groups (Effects, Music, Speech, Interface) each have a volume; `setReverb()` sets the shared
  reverb, `PlayParams::reverb` each voice's send.
- The mixer reads a sound while it plays: `stopSound()` before releasing it.
- `Music` reads a WAV (16-bit) or VAG file on a thread of its own into a ring of buffers
  (`MusicOptions`), and loops at the file's loop point.
- `tools/vagconv.py in.wav out.vag [--loop | --loop-start FRAME]` encodes PS-ADPCM, a quarter
  of the size of 16-bit PCM; it keeps a WAV's `smpl` loop.
- `stats()`: voices playing, underruns since init, the mix job's SPU time per block (on
  hardware about 15 to 50 µs for 4 or 5 voices, up to 120 µs for all 16).

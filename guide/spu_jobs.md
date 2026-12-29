# SPU jobs {#guide_spu}

Reference: [SpuJobs](@ref nucleus::SpuJobs), [SpuJob](@ref nucleus::SpuJob), [SpuProgram](@ref nucleus::SpuProgram), [SpuFence](@ref nucleus::SpuFence), [BuiltinJobs](@ref nucleus::BuiltinJobs).

`SpuJobs` runs short SPU programs on a libspumars job queue, on 5 SPUs by default.

```cpp
SpuJobs jobs;       jobs.init();
SpuProgram program; BuiltinJobs::load(program, BuiltinJobs::Id::Transform);
SpuFence fence;     fence.init();

SpuJob job;                                      // unchanged until the job finished
job.reset(program);
job.addInput(in, bytes);                         // 16-byte aligned, up to 16 KB each
job.setOutputSize(bytes);
auto *p = job.params<NucleusTransformParams>();  // the job's own data
p->out_ea = reinterpret_cast<uintptr_t>(out);
jobs.submit(job, fence);                         // or submitList()
fence.wait();
```

- Job descriptors and the data jobs use must not be on a PPU stack: SPU DMA doesn't reach it
  and the job hangs silently. `submit()` refuses such addresses; keep them static or on the heap.
- Built-in jobs are `spu/<name>.c`, with their parameters in `include/nucleus/spu/<name>_job.h`.
  `$(MAKE) -C $(NUCLEUS)/spu SRCDIR=$(CURDIR)/spu OUTDIR=...` builds a game's own; see
  `samples/spu_demo`.
- Synchronizing with the GPU: the GPU writes and waits for labels (`gpuWriteLabel()`,
  `gpuWaitLabel()` for an exact value; indices from `Renderer::kUserLabelFirst` are free). The
  SPUs use `nucleus_wait_label()`, `nucleus_write_label()`, `nucleus_atomic_add()` and
  `nucleus_put_wait()` from `spu/nucleus_sync.h`. Use one label per frame in flight: the next
  frame's jobs can finish before the GPU waits for this frame's.
- Few long jobs do not reach every SPU: an SPU takes two jobs from the queue at once, and up to two
  more while the last one runs, and keeps them. For jobs that share out their work by a counter
  (`nucleus_atomic_add()`), as the light and MLAA jobs do, submit three for each SPU, and let the GPU wait
  for the finished work, not for the number of finished jobs.
- A second queue, for a game's own work beside `DeferredSpu`: `queue.init(jobs, config)` shares
  the SPUs of `jobs`. Jobs start in order within a queue, so there they would wait behind the
  light jobs; in a second one they run while those wait for the G-buffer. A queue keeps an SPU
  until it has no job left to start, `config.priority` only decides who gets it then: too much
  work delays the lights. camera_demo's close view, the heaviest, has room for 22.5 ms of SPU
  time per frame in jobs of 0.5 ms that don't use main memory; from 25 ms on some frames' work
  is late, and from about 32 ms the frame rate drops. 3 SPUs for the second queue instead of 5
  made no difference. `--bench --spu-load <SPUs>` (profile builds) measures it.

# autoresearch

This is an experiment to have the LLM do its own research.

## Setup

To set up a new experiment, work with the user to:

1. **Agree on a run tag**: propose a tag based on today's date (e.g. `apr15`). The branch `autoresearch/<tag>` must not already exist — this is a fresh run.
2. **Create the branch**: `git checkout -b autoresearch/<tag>` from current main.
3. **Read the in-scope files**: The repo is small. Read these files for full context:
   - `program.md` — this file.
   - `src/dual_arm_webcam_teleop/dual_arm_webcam_teleop/teleop_node.py` — the file you modify. Camera capture, MediaPipe hand tracking, EMA smoothing, publish gating, latency tracing.
   - `autoresearch/collect_trace.py` — fixed collection harness. Do not modify.
   - `benchmark.mjs` — fixed benchmark analyser. Do not modify.
4. **Verify the harness works**: run a quick sanity check:
   ```
   autoresearch/.venv/bin/python3 autoresearch/collect_trace.py \
     --duration 10 --out /tmp/sanity_trace.jsonl
   node benchmark.mjs --trace /tmp/sanity_trace.jsonl --min-samples 10
   ```
   If the benchmark prints numbers without error, the setup is working.
5. **Initialize results.tsv**: create `autoresearch/results.tsv` with just the header row. The baseline will be recorded after the first run.
6. **Confirm and go**: confirm setup looks good.

Once you get confirmation, kick off the experimentation.

## Experimentation

Each experiment collects a **120-second trace** (wall clock, excluding startup), then evaluates it with the benchmark. The collection duration is fixed — you never change it.

**What you CAN do:**
- Modify `teleop_node.py` — this is the **only** file you edit. Everything is fair game: default parameter values, MediaPipe model settings, frame resolution before processing, threading, EMA alpha, publish gating frequency, dead-zone logic, etc.
- The collect harness mirrors the pipeline in `teleop_node.py`. If you change structural logic (e.g. the processing pipeline or the publish gate), also mirror the change in `autoresearch/collect_trace.py`'s `collect()` function so the benchmark stays representative.

**What you CANNOT do:**
- Modify `benchmark.mjs`. It is the fixed metric.
- Install new packages or add dependencies. You can only use what is already importable in `autoresearch/.venv`.

**The goal is simple: get the lowest `capture_to_publish_p95_ms`.** Lower is better — it means the hand position reaches the robot faster. Since the collection time is fixed, you don't need to worry about run time. Everything is fair game: resolution, model complexity, threading, publish rate.

**The four latency stages** (each row in the trace is one camera frame):

```
loop_start_ns ──► frame_ready_ns ──► process_done_ns ──► publish_done_ns
                        │                   │
              [MediaPipe cost]   [control math + publish gate]

capture_to_process  = frame_ready_ns → process_done_ns   ← vision stage
process_to_publish  = process_done_ns → publish_done_ns  ← gating stage
capture_to_publish  = frame_ready_ns → publish_done_ns   ← PRIMARY METRIC
```

**Simplicity criterion**: all else being equal, simpler is better. A small improvement that adds ugly complexity is not worth it. Conversely, removing something and getting equal or better results is a great outcome — that's a simplification win. A 1 ms p95 improvement from 30 lines of threading code? Probably not worth it. A 5 ms improvement from changing two default values? Definitely keep.

**The first run**: your very first run should always be to establish the baseline, so run the collection harness on `teleop_node.py` as-is.

## Output format

Once the benchmark finishes it prints a summary like this:

```
=== Teleop Latency Benchmark ===
rows_total:      3600
tracked_ratio:   87.3%
publish_ratio:   42.1%

capture_to_process_ms:  count=3600 mean=18.40 p50=17.20 p95=28.50 p99=42.10 max=93.20 ms
process_to_publish_ms:  count=3600 mean=4.20  p50=0.10  p95=83.10 p99=83.80 max=84.30 ms
capture_to_publish_ms:  count=3600 mean=22.60 p50=22.00 p95=84.20 p99=84.80 max=110.20 ms
publish_period_ms:      count=1516 mean=79.10 p50=83.10 p95=84.10 p99=84.50 max=121.30 ms

recommendations:
- ...
```

Extract the key metric:

```bash
grep "capture_to_publish_ms:" run.log
```

## Logging results

When an experiment is done, log it to `autoresearch/results.tsv` (tab-separated, NOT comma-separated — commas break in descriptions). **Do not commit results.tsv** — leave it untracked by git.

The TSV has a header row and these columns:

```
run_tag	capture_to_publish_p95_ms	capture_to_publish_p99_ms	capture_to_process_p95_ms	process_to_publish_p95_ms	publish_period_p95_ms	rows_total	status	description
```

1. git commit hash (short, 7 chars)
2. `capture_to_publish_p95_ms` — the primary metric (use 0.000 for crashes)
3. `capture_to_publish_p99_ms`
4. `capture_to_process_p95_ms` — vision stage
5. `process_to_publish_p95_ms` — gating stage
6. `publish_period_p95_ms` — how often a publish actually fires
7. `rows_total` — number of frames collected
8. status: `keep`, `discard`, or `crash`
9. short text description of what this experiment tried

Example:

```
run_tag	capture_to_publish_p95_ms	capture_to_publish_p99_ms	capture_to_process_p95_ms	process_to_publish_p95_ms	publish_period_p95_ms	rows_total	status	description
a1b2c3d	84.200	84.800	28.500	83.100	84.100	3600	keep	baseline
b2c3d4e	32.100	38.400	21.200	10.900	83.100	3720	keep	model_complexity=0 + resize 320x240 + publish_hz=30
c3d4e5f	85.300	86.100	28.900	84.200	84.200	3580	discard	lower det_confidence only, no gain
d4e5f6g	0.000	0.000	0.000	0.000	0.000	0	crash	threading attempt (import error)
```

## The experiment loop

The experiment runs on a dedicated branch (e.g. `autoresearch/apr15`).

LOOP FOREVER:

1. Look at the git state: the current branch and commit we're on.
2. Tune `teleop_node.py` with an experimental idea by directly hacking the code.
3. `git commit`
4. Run the experiment:
   ```bash
   autoresearch/.venv/bin/python3 autoresearch/collect_trace.py \
     --duration 120 --out /tmp/teleop_latency_trace.jsonl > run.log 2>&1
   node benchmark.mjs \
     --trace /tmp/teleop_latency_trace.jsonl \
     --results-tsv autoresearch/results.tsv \
     --run-tag $(git rev-parse --short HEAD) \
     --status keep \
     --description "experiment description" >> run.log 2>&1
   ```
   Redirect everything — do NOT use tee or let output flood your context.
5. Read out the results: `grep "capture_to_publish_ms:" run.log`
6. If the grep output is empty, the run crashed. Run `tail -n 50 run.log` to read the error and attempt a fix. If you can't get things to work after more than a few attempts, give up.
7. Record the results in `autoresearch/results.tsv` (the `--results-tsv` flag above does it automatically — remember to set the correct `--status` and `--description`).
8. If `capture_to_publish_p95_ms` improved (lower), you "advance" the branch, keeping the git commit.
9. If equal or worse, `git reset --hard HEAD~1` to discard the commit and return to baseline.

The idea is that you are a completely autonomous researcher trying things out. If they work, keep. If they don't, discard. You advance the branch only when things improve.

**Timeout**: each experiment collects for exactly 120 s. If `collect_trace.py` is still running after 150 s, kill it and treat it as a crash.

**Crashes**: if a run crashes (OpenCV error, import error, etc.), use your judgment. If it's something easy to fix (a typo, a missing parameter), fix and re-run. If the idea is fundamentally broken, skip it, log `crash`, and move on.

**NEVER STOP**: once the experiment loop has begun (after the initial setup), do NOT pause to ask the human if you should continue. Do NOT ask "should I keep going?" or "is this a good stopping point?". The human might be asleep or away from their computer and expects you to continue working *indefinitely* until you are manually stopped. You are autonomous. If you run out of ideas, think harder:
- Re-read the benchmarker's `recommendations:` output — it points at the dominant stage.
- Try reducing frame resolution before MediaPipe: `cv2.resize(frame, (320, 240))`.
- Try `model_complexity=0` in the `mp.solutions.hands.Hands()` constructor.
- Try setting `cv2.CAP_PROP_BUFFERSIZE` to 1 to prevent stale frames from buffering.
- Try raising the `publish_hz` default to 30.
- Combine near-misses: resolution + model complexity + higher rate together.
- Try a dedicated camera-read thread so MediaPipe never blocks on `cap.read()`.
- Consider whether `ema_alpha` affects jitter (p99) even if p95 is unchanged.

The loop runs until the human interrupts you, period.

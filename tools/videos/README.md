# TCC videos

Sources of the defense videos: the scenarios live in [`scenarios/videos_tcc/`](../../scenarios/videos_tcc/)
(one study file per set, `conjunto1..3`), the recording and data tools here. Rendered videos are
never committed (`*.mp4`, `*.avi`... are in `.gitignore`).

## Regenerate a set

1. Start the simulation (Gazebo or Isaac Sim) and, in another terminal, the recorder:

       python3 tools/videos/video_recorder.py --out <dir>

   For every run it writes `<dir>/<run_id>/`: `externa.avi` (spectator camera, `/spectator/image`),
   `camera_bordo.avi` (on-board camera), `*_stamps.csv` (simulation stamp of each frame) and
   `run.yaml` (run window, engagement start, real-time factor).
2. Run the set as a study, e.g.:

       aero study scenarios/videos_tcc/conjunto1.yaml

   Each run is also recorded as a session (MCAP) in `datasets/`.
3. Data for the overlays and captions, from the session:

       python3 tools/videos/mcap_overlay_data.py <session> overlay.json
       python3 tools/videos/mcap_metrics.py <session> metrics.json --t0 T --t1 T --d-ref 7

## Tools

| File | What it does |
|---|---|
| `video_recorder.py` | Records the spectator and on-board cameras of each run (MJPEG + frame stamps) |
| `mcap_overlay_data.py` | Detections and pursuit status of a session, for the GCS-style overlay |
| `mcap_metrics.py` | Distance error, settling time and overshoot per phase, from the TFs |
| `dump_topics.py`, `tf_at.py`, `tf_frames.py` | Inspect a session: messages, TF positions at an instant, TF frames |

The composition step (overlay drawing, side-by-side layout, clips) is kept outside this repository.

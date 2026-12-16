# HomeEgo-1K

Project page for HomeEgo-1K, 1,000 hours of egocentric video from real homes with measured 3D hand and head motion and a simulation-ready model of each home.

- `/` — overview page (`index.html`, `media/`)
- `/viewer/` — interactive 3D viewer of the sample flat
- `/v1/` — previous version of the viewer

Static site, no build step. For a local preview run `python3 serve.py 8000` and visit http://127.0.0.1:8000/ (the server supports video range requests).

Includes three.js r147 (MIT) and Shadow Hand (BSD-3-Clause, Shadow Robot Company).

Memories.ai · research preview · data licence to be announced

# HomeEgo-1K

Explore Sample flat and replay seven recorded chores. Choose a room to walk there. Select a recording for synchronized head camera, measured hand joints and wrist paths. Show controls the overlays, including Shadow Hand on the first two recordings. Use the view buttons or number keys 1–4. Click doors or drawers to operate them. Use Space to play, arrows to step, and W A S D with Q E to walk and turn.

This static site works from a subdirectory with no build step. For a local preview run `python3 serve.py 8000` here (serves this folder only) or `python3 serve.py 8000` at the site root and visit http://127.0.0.1:8000/viewer/. The server supports video range requests. Use a current browser with WebGL, ES modules and gzip DecompressionStream.

The viewer loads compressed geometry, low-resolution material previews and diffuse light maps first, then streams finer surface detail. Reflections are generated from the scene in the browser. The camera recording is the only live-action video. Details on measured and simulated motion are available under About.

Includes three.js r147 (MIT) and Shadow Hand (BSD-3-Clause, Shadow Robot Company).

Memories.ai · research preview · data licence to be announced

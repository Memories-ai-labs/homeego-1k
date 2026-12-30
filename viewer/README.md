# HomeEgo-1K

Explore Sample flat and replay seven recorded chores. Choose a room to walk there. Select a recording for synchronized head camera, measured hand joints and wrist paths. Show controls the overlays, including Shadow Hand on the first two recordings. Use the view buttons or number keys 1–4. Click doors or drawers to operate them, or drag them open. Drag any of the 11 task tools to pull it with a limited force; it swings, bumps into things and settles when released. "Put back" returns the tools to their start. Use Space to play, arrows to step, and W A S D with Q E to walk and turn.

This static site works from a subdirectory with no build step. For a local preview run `python3 serve.py 8000` and visit http://127.0.0.1:8000/. The server supports video range requests. Use a current browser with WebGL, ES modules and gzip DecompressionStream.

The viewer loads compressed geometry, material previews and baked light maps first, then streams finer surface detail. The maps capture daylight, ceiling lights, bounced light and contact shadows. The browser renders reflections from the room as you move. Smaller devices use reduced light maps and nearby reflection probes to save memory. The camera recording is the only live-action video. Details on measured and simulated motion are available under About.

`physics.js` is a small rigid-body engine written for this viewer. `soft.js` bends the mop yarn and the bristles: a few guide strands per tool are simulated and the drawn strands follow them. `data/physics.json` holds the collision shapes of the room and the tools, with mass, inertia and friction.

Includes three.js r147 (MIT) and Shadow Hand (BSD-3-Clause, Shadow Robot Company).

Memories.ai · December 2026

## Data notes

- Chopping, knife pose (`data/seg_sample_0.json`, `tool`): 10 Hz. `measured` is 1 where a measured pose lies within one video frame (1/30 s) and 0 where it does not; `frames_from_measured` is the distance in video frames (never more than 2 here). Filled poses move rigidly with the right hand, using the grip of the nearest measured frame.
- Chopping, height: head, hands and knife are all raised by 2.6 cm (`dz`, in metres). Without this the measured blade ends 2.6 cm below the board top at the bottom of the strokes.
- Entrance cabinet: the contact marker is the moment the measured fingertips, within 8 cm of the door's pull edge, start to move with the door. The first touch can be earlier.
- Task tools (`data/physics.json`): masses, inertia and friction are estimates (material and volume, not weighed). So is the stiffness of yarn and bristles. The cutting board and the knife start where they were recorded. The spin mop and the cream dustpan lie near the place where they were seen. The other seven tools were in use in the recordings, but their place on the balcony is our choice, not a measurement.

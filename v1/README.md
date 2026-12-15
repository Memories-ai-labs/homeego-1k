# HomeEgo-1K

An interactive 3D page: one real flat (the "sample flat") rebuilt as a simulation-ready room, with household chores recorded in it.

- The room: rebuilt from a scan walk; lighting baked into its textures. 61 doors, cabinet doors and drawers open and close (click one).
- Recorded segments: head-camera path and both hands (21 joints each) of a person doing chores in this flat, replayed in the room.
  Free / follow / first-person / walk views; timeline with speed and frame stepping; 中 / EN switch (`?lang=zh`).
- Chopping: the knife follows its measured pose; the hall-cabinet segment shows a physics replay of the door with a simulated hand.
- Optional dexterous hand: Shadow Hand replay of the same motions.
- Head camera: each segment's own head-camera recording (left eye, rectified, 640x480) plays in the camera frustum and in a small
  picture-in-picture, in step with the timeline. Faces and legible notices are pixelated.

Static site, no build step. GitHub Pages serves byte ranges, so the videos seek with the timeline. Locally, run `python3 serve.py 8000`
(a static server with HTTP range support; `python3 -m http.server` has none, so video seeking would not work) and open http://127.0.0.1:8000/.
Textures are KTX2 (Basis Universal, transcoded in the browser) with JPEG fallback.

Third-party code and models: three.js r147 (MIT), Basis Universal transcoder (Apache-2.0), Shadow Hand model (BSD-3, Shadow Robot Company).

Memories.ai · research preview, data licence to be announced.

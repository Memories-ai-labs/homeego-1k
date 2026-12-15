# HomeEgo-1K

An interactive 3D page: one real flat (the "sample flat") rebuilt as a simulation-ready room, with household chores recorded in it.

- The room: rebuilt from a scan walk; lighting baked into its textures. 61 doors, cabinet doors and drawers open and close (click one).
- Recorded segments: head-camera path and both hands (21 joints each) of a person doing chores in this flat, replayed in the room.
  Free / follow / first-person / walk views; timeline with speed and frame stepping; 中 / EN switch (`?lang=zh`).
- Chopping: the knife follows its measured pose; the hall-cabinet segment shows a physics replay of the door with a simulated hand.
- Optional dexterous hand: Shadow Hand replay of the same motions.

Static site, no build step: serve the folder with any web server (e.g. `python3 -m http.server`) and open `index.html`.
Textures are KTX2 (Basis Universal, transcoded in the browser) with JPEG fallback.

Third-party code and models: three.js r147 (MIT), Basis Universal transcoder (Apache-2.0), Shadow Hand model (BSD-3, Shadow Robot Company).

Memories.ai · research preview, data licence to be announced.

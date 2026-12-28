# MimicKit_VaM_Web

**Run a physics-based AI character in your browser and synchronize its movements with Virt-A-Mate (VaM).**

[**Launch MimicKit VaM Web**](https://yuyaslabo.github.io/MimicKit_VaM_Web/) · [Download VaM Plugins & Windows Bridge](https://github.com/yuyaslabo/MimicKit_VaM_Web/releases) · [Original Newton Project](https://github.com/yuyaslabo/MimicKit_VaM)

> **Try the Offline Demo**  
> Open the Web App without starting the Windows Bridge. The demo starts automatically with randomly placed furniture. You can watch the character walk, approach furniture, and sit down without installing VaM or the Bridge.

> **Disclaimer**  
> This is an unofficial community project. It is not affiliated with, associated with, or endorsed by MimicKit or MeshedVR.

[Setup](#setup--connect-to-vam) · [VR Controls](#vr-controls) · [Desktop Controls](#desktop-controls) · [VaM Sync Demo](#vam-sync-demo) · [Run From Source](#run-from-source) · [Troubleshooting](#troubleshooting)

## Latest Updates

### v1.6.1 — Minor Fixes

- Fixed minor issues with Natural Head Facing.

### v1.6.0 — Natural Facing & Autonomous Roaming in VaM

- **Natural Head Facing** lets the character turn its head toward the player while stationary.
- **VaM Sync Demo** lets the character roam the VaM scene and choose furniture autonomously.
- **Furniture Position Control** lets you change where the character sits on larger furniture, such as beds.
- **Windows Bridge v1.1.1** includes minor fixes to `VaM_Web_Bridge.exe`.

### v1.5.0 — Furniture Interaction Update

- Added furniture selection, sitting, and automatic fall recovery.
- Added VR hand contact feedback and Desktop Mode controls.
- Introduced the portable Windows Bridge v1.1.0 and adjustable leg scaling for different character heights.

## Abstract

**MimicKit_VaM_Web** is a browser-based adaptation of [MimicKit_VaM](https://github.com/yuyaslabo/MimicKit_VaM). It brings a physically simulated character trained with [MimicKit](https://github.com/xbpeng/MimicKit) into a VaM scene, where the player can interact with it using VR controllers or desktop controls.

The Web App runs **MuJoCo WebAssembly (WASM)** for physics and **ONNX Runtime Web** for policy inference. The Windows Bridge maps the simulated humanoid's pose to VaM control points and relays tracking, contact, and furniture data back to the browser. VaM renders the character and scene.

## Architecture

```mermaid
flowchart TD
    A["Web App · MuJoCo WASM and ONNX Runtime Web"]
    B["Windows Bridge · Pose retargeting"]
    C["VaM · Person and Scene plugins"]
    A -->|"WebSocket · Pose and support forces"| B
    B -->|"UDP 9998 · Control point poses"| C
    C -->|"UDP 9999 · Controllers and HMD"| B
    C -->|"UDP 9001 · Furniture transforms"| B
    C -->|"UDP 9997 · Contact feedback"| B
    B -->|"WebSocket · Tracking, furniture and contact data"| A
```

The browser and Bridge run on the same PC and communicate over `ws://127.0.0.1:8765`. VaM can run on that PC or on another PC on the local network.

## Features

The Web App switches between three trained policies to control a 29-DoF G1 humanoid.

| Policy | Model | Behavior |
| --- | --- | --- |
| Walking | `location.onnx` | Walk toward a target, follow the player, and change facing direction. |
| Recovery | `recovery.onnx` | Get back up after a fall. |
| Furniture | `furniture.onnx` | Climb onto furniture, sit, reposition, and get off. |

- **Navigation** adjusts walking targets around obstacles and uses A* pathfinding when the direct route is blocked.
- **Physical interaction** lets you grab and pull the character. The ContactFeedback plugin also sends contact data from VaM back to the simulation.
- **Pose synchronization** combines adjustable leg scaling with height compensation based on the forces supporting the character.
- **Simulation controls** let you follow the character with the camera, inspect collision shapes, and adjust actuator settings and action noise.

## Requirements

For the **Offline Demo**, use a modern browser with WebAssembly and WebGL support.

For **VaM Mode**, you also need Virt-A-Mate and the following two packages from [GitHub Releases](https://github.com/yuyaslabo/MimicKit_VaM_Web/releases).

| Package | Where to use it |
| --- | --- |
| [VaM_Plugin_v1.6.1.zip](https://github.com/yuyaslabo/MimicKit_VaM_Web/releases/download/v1.1.1/VaM_Plugin_v1.6.1.zip) | On the PC running VaM. |
| [VaM_Web_Bridge_Portable_v1.1.1.zip](https://github.com/yuyaslabo/MimicKit_VaM_Web/releases/download/v1.1.1/VaM_Web_Bridge_Portable_v1.1.1.zip) | On the Windows PC running the browser. |

The portable Bridge includes its Python runtime. A VR headset is optional in Desktop Mode.

## Setup — Connect to VaM

### Recommended Startup Order

1. In VaM, set the Person Atom's **Main Controller** position and rotation to **`(0, 0, 0)`**. Load the following four plugins.

   | Plugin | Load on | Purpose |
   | --- | --- | --- |
   | `Receiver_mimickit_public.cs` | Person | Receive character motion and control head facing. |
   | `ContactFeedback_mimickit_public.cs` | Person | Send contact feedback between VR hands and the character's body. |
   | `VRhand_mimickit_public.cs` | Scene | Send controller and headset (HMD) tracking data and provide desktop controls. |
   | `Atom_sync_mimickit_public.cs` | Scene | Send furniture Atom positions and rotations. |

2. Open [**MimicKit VaM Web**](https://yuyaslabo.github.io/MimicKit_VaM_Web/). The Offline Demo starts while the Bridge is disconnected.
3. Extract the entire portable Bridge ZIP. Keep the files together and run **`VaM_Web_Bridge.exe`** on the same PC as your browser.
4. In the Web App, open **3 Policies / VaM Bridge** and check that **Bridge state** reads **connected**. The Web App automatically stops the Offline Demo and switches to **VaM Mode**.
5. Use [VR Controls](#vr-controls) or [Desktop Controls](#desktop-controls). The character starts in **STAY**. Switch to **FOLLOW** to have it follow you.

## Configuration

### Character Height Adjustment

Open `bridge_config.json` next to `VaM_Web_Bridge.exe`. Adjust the existing `vam_leg_scale` value and restart the Bridge.

| Character height | Suggested `vam_leg_scale` |
| --- | --- |
| Standard VaM character | `1.45` (default) |
| Approximately 160 cm | `1.32` (the developer's setting) |

If the character floats above the ground, decrease the value. If the knees bend unnaturally, increase it.

### Bridge Destination IP

**Single PC** — Leave `udp_host` and the VaM plugins' destination IP addresses at `127.0.0.1`.

**Two PCs** — Configure both directions of communication.

1. In `bridge_config.json`, set `udp_host` to the LAN IP address of the **VaM PC**. Restart the Bridge.
2. In the **VRhand**, **Atom_sync**, and **ContactFeedback** plugin UIs, set the IP address sliders to the LAN IP address of the **Bridge PC**.
3. Keep the browser on the Bridge PC. The WebSocket address stays at `ws://127.0.0.1:8765`.

### Ports

| Port | Direction | Data |
| --- | --- | --- |
| TCP 8765 | Browser ↔ Bridge | WebSocket connection for simulation poses, support forces, and relayed VaM data |
| UDP 9998 | Bridge → VaM | Poses for 19 character control points |
| UDP 9999 | VaM → Bridge | Controller poses, triggers, and HMD tracking (`VRH1`) |
| UDP 9001 | VaM → Bridge | Furniture positions and rotations (`ENV1`) |
| UDP 9997 | VaM → Bridge | Contact feedback (`VFC1`) |

The Web App loads pre-registered furniture geometry from XML files. It does not require live shape registration over UDP 9002.

## VR Controls

A **double-trigger** means pressing and releasing the same trigger twice in quick succession. For a downward gesture, point the controller toward the floor.

| Mode | Action | Result |
| --- | --- | --- |
| Walking or Furniture | Hold either trigger near the character | Grab and pull the character. Release to let go. |
| Walking | Point the left controller down and double-trigger | Toggle **FOLLOW / STAY**. |
| Walking | Point the left controller at supported furniture and double-trigger | Select the furniture and start the approach. |
| Approaching furniture | Point the left controller down and double-trigger | Cancel the approach. |
| Furniture | Point the left controller down and double-trigger | Get off the furniture and switch to **STAY**. |
| Walking | Point the right controller in the desired direction and double-trigger | Set a fixed facing target. |
| Walking | Point the right controller down and double-trigger | Face the player again. |
| Furniture | Move the right controller to the desired position and double-trigger | Update the character's position on the furniture. |

**STAY** keeps the walking target fixed in the scene. **FOLLOW** updates it as the player moves.

### Furniture Position Control

On a bed or other large piece of furniture, wait until the character is seated. Move your right controller over the spot you want the character to move to, then double-trigger.

The character moves toward the nearest valid spot based on the controller's **physical position**. Pointing the controller at a distant spot will have no effect on the destination.

## Desktop Controls

Open the **`VRhand_mimickit_public.cs`** Scene plugin UI in VaM. These buttons emulate VR controller actions.

| Button | How to use it |
| --- | --- |
| **Furniture Selection** | Move the camera close to the furniture, aim at it, and press the button. |
| **Follow / Stay** | Toggle following while walking, cancel an approach, or leave furniture and stay nearby. |
| **Set Direction (Walking mode only)** | Aim the camera in the desired direction and press the button. |
| **Look at me (Walking mode only)** | Have the character face the camera again. |
| **Update Position (Furniture mode only)** | Update the character's target position on the current furniture. |

## VaM Sync Demo

To let the character roam your **current VaM scene**, connect the Bridge and wait for furniture synchronization. Then enable **VaM Sync Demo** at the top of the Web App's right-hand control panel.

The character chooses eligible furniture at random, walks over, and climbs onto it. It tries other available items before repeating a selection.

- Adjust **VaM Sync Demo Settings → Furniture time (s)** to change how long the character spends on each item.
- Check **Eligible furniture** and **Target Atom** in the same panel to see which items are available and which one the character selected.
- Grabbing and contact feedback remain active. Turn off **VaM Sync Demo** to resume manual navigation.

## Furniture Collision Synchronization

The Web App supports **all 18 furniture objects featured in the demo video**. It matches the Atom IDs sent by VaM to pre-registered collision models. The Atom_sync plugin updates each object's position and rotation while the simulation runs.

For custom builds, place compound-box MJCF files named `atom_<AtomID>.xml` in [mujoco_g1_web/public/furniture/](mujoco_g1_web/public/furniture/). The numeric ID must match the one sent by VaM. Restart the development server or rebuild the Web App to regenerate `manifest.json`.

An item can act as an obstacle even if it has no suitable sitting surface or safe approach. An unregistered Atom has no collision model in the Web App.

## Notes & Limitations

- Keep the VaM plugins and Windows Bridge up to date together.
- Keep furniture upright. Rotation around the vertical axis is supported. Pitch and roll are unsupported.
- Furniture parented to a SubScene is unsupported.
- Scaling furniture requires updated XML geometry. Box-based colliders approximate curved surfaces.
- **Single-PC VR** has been tested successfully with relatively lightweight VaM scenes. Detailed performance testing is still pending.

## Run From Source

The three-policy Web App is in [mujoco_g1_web/](mujoco_g1_web/). The GitHub Pages build uses Node.js 22. From the repository root, run the following commands.

```bash
cd mujoco_g1_web
npm install
npm run dev
```

Open the local URL printed by Vite. To build and preview the production version, stop the development server and run these commands in the same directory.

```bash
npm run build
npm run preview
```

Both `npm run dev` and `npm run build` regenerate the furniture manifest and copy the required MuJoCo and ONNX Runtime Web assets into `public/`. The [GitHub Pages workflow](.github/workflows/deploy-mujoco-pages.yml) sets `GITHUB_PAGES_BASE` to `/MimicKit_VaM_Web/` for deployment.

### Relevant Files

Web App paths below are relative to `mujoco_g1_web/`.

| File or directory | Role |
| --- | --- |
| [src/main.js](mujoco_g1_web/src/main.js) | Main simulation loop, inference, and control panel |
| [src/web_runtime.js](mujoco_g1_web/src/web_runtime.js) | Policy switching and WebSocket communication |
| [src/target_navigation.js](mujoco_g1_web/src/target_navigation.js) | Player following, obstacle avoidance, and A* pathfinding |
| [src/furniture_controller.js](mujoco_g1_web/src/furniture_controller.js) | Furniture selection, approach, positioning, and exit |
| [src/furniture_assets.js](mujoco_g1_web/src/furniture_assets.js) | Collider loading and surface detection |
| [src/vr_direct_grab.js](mujoco_g1_web/src/vr_direct_grab.js) | Physical grabbing |
| [src/contact_support.js](mujoco_g1_web/src/contact_support.js) | Support forces for height compensation |
| [src/offline_demo.js](mujoco_g1_web/src/offline_demo.js) | Offline Demo with randomly placed furniture |
| [src/vam_demo.js](mujoco_g1_web/src/vam_demo.js) | Autonomous navigation in a synchronized VaM scene |
| `public/location.onnx`, `public/recovery.onnx`, `public/furniture.onnx` | Trained policy models |
| `public/g1_collision.xml` | Humanoid physics model and actuators |
| `public/g1.xml`, `public/meshes/` | Visual G1 model and meshes |
| `public/furniture/` | Pre-registered furniture collision models |

The repository root also contains the [VaM plugin sources](VaM_Plugin_v1.6.1/) and the [Windows Bridge build kit](VaM_Web_Bridge_Portable_BuildKit/).

## Troubleshooting

Start with **3 Policies / VaM Bridge** in the Web App. **Bridge state** shows the browser connection. The **Pose**, **VRH1**, **ENV1**, and **VFC1** counters help identify which data is reaching its destination.

| Symptom | What to check |
| --- | --- |
| The Offline Demo keeps running. | Start the Bridge on the browser PC. Check TCP 8765, browser permissions for local connections, and the browser console for WebSocket errors. |
| The Bridge connects but the character does not move. | Check that **Pose** increases, the Receiver plugin is on the correct Person, and `udp_host` points to the VaM PC. Check UDP 9998 and the Person's Main Controller transform. |
| The character stays in place instead of following. | Switch from **STAY** to **FOLLOW**. If **VRH1** is not increasing, check the VRhand plugin's destination IP and UDP 9999. |
| Furniture is missing or the Sync Demo is waiting. | Check **ENV1**, the Atom_sync plugin's destination IP, and UDP 9001. If packets arrive, check the Atom ID and **VaM Sync Demo Settings → Eligible furniture**. |
| VR hand contact has no effect. | Check the ContactFeedback Person plugin, UDP 9997, the **VFC1** counter, and **VaM Contact (VFC1) → Apply VFC1**. |
| The character floats or bends its knees excessively. | Adjust [Character Height](#character-height-adjustment) and restart the Bridge. |
| A local build fails to load MuJoCo or ONNX. | Run the commands from `mujoco_g1_web/`. Check the browser console for missing WASM assets or policy files. |

MuJoCo and Newton use different physics and contact solvers. Similar policy inputs and actuator settings can produce different movements.

## Project Origin and Credits

This project is derived from [yuyaslabo/MimicKit_VaM](https://github.com/yuyaslabo/MimicKit_VaM), which is based on [MimicKit](https://github.com/xbpeng/MimicKit).

Core technologies include [MuJoCo](https://mujoco.org/), [ONNX Runtime Web](https://onnxruntime.ai/), [Three.js](https://threejs.org/), and [Virt-A-Mate](https://www.virtamate.com/).

Refer to the upstream repositories and applicable licenses for copyright and redistribution requirements.

**Developed by [AIVRLab / yuyaslabo](https://github.com/yuyaslabo).**

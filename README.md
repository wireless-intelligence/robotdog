# 🐕 robotdog

> **A complete Unitree Go2 motion library + browser-native 3D visualization.**
> 25 motion primitives, real Unitree meshes in Three.js, MIT.

![hero](Started.png)

[![License](https://img.shields.io/badge/license-MIT-3ecf8e)]() [![Three.js](https://img.shields.io/badge/three.js-0.160-7c5cff)]() [![MuJoCo](https://img.shields.io/badge/mujoco-3.0%2B-ff8a4c)]() [![Status](https://img.shields.io/badge/status-demo-yellow)]()

---

## What is this

A complete **Unitree Go2 quadruped motion library + browser-native 3D viz**.

- **25 motion primitives** spanning basic (stand / sit / wave / trot), high-difficulty (gallop / vault / backflip / handstand), and extreme (continuous_backflip / spin_360_air / biped_walk / hurdle_jump / stair_climb).
- **Two ways to run**:
  - Python + MuJoCo native viewer (desktop)
  - **Browser Three.js using REAL Unitree Go2 meshes** (zero install — just open `viz/index.html` via a local HTTP server)
- No RL, no neural net — pure joint-angle programming + smoothstep interpolation.

---

## 🎬 Quick start (browser viz)

```bash
git clone https://github.com/wireless-intelligence/robotdog
cd robotdog

# Option A — Python http server
python3 -m http.server 8765 --directory viz
#   → open http://localhost:8765/

# Option B — Node
npx serve viz -p 8765

# Option C — provided helper
bash scripts/serve.sh 8765
```

After opening `http://localhost:8765/`:
- Wait for the 16 Unitree OBJ meshes to finish loading (~28 MB, ~5–15 s on first load).
- Click any motion button at the bottom to see the Go2 run / jump / flip.
- **▶ PLAY EXTREME 5** runs the extreme suite: continuous backflip / 360° air spin / biped walk / hurdle jump / stair climb.
- Top bar: SPEED slider, Pause, Replay, Loop, Camera Follow, Recenter.

## 🎮 MuJoCo native (Windows, one command)

```bash
pip install -r python/requirements.txt
# No unitree_sdk2py needed — the runner drives mj_data.ctrl directly.
py python/go2_windows_runner.py freestyle   # 6-act routine
py python/go2_windows_runner.py extreme     # 6 high-difficulty motions
py python/go2_windows_runner.py tricks      # 7 tricks
py python/go2_windows_runner.py dance       # dance routine
```

(macOS / Linux: replace `py` with `python3`.)

## 🤖 MuJoCo with Unitree SDK (Linux / WSL, full DDS pipeline)

Install [`unitree_sdk2_python`](https://github.com/unitreerobotics/unitree_sdk2_python) first, then:

```bash
# Terminal 1 — sim
cd /path/to/unitree_mujoco/simulate_python && python3 unitree_mujoco.py

# Terminal 2 — demo
cd python && python3 demo_freestyle.py
```

---

## 📋 All 25 motions

### Basic (14)
| # | Name | What it does |
|---|---|---|
| 1 | `stand` | Rise from crouch to default STAND_POSE |
| 2 | `crouch` | Lower into a crouch |
| 3 | `sit` | Sit (rear legs folded) |
| 4 | `bow` | Bow (front legs folded) |
| 5 | `wave_left` | Left front paw wave ×3 |
| 6 | `wave_right` | Right front paw wave ×3 |
| 7 | `trot` | Diagonal trot for N steps |
| 8 | `jump` | Standard vertical jump |
| 9 | `dance_shimmy` | Shimmy dance |
| 10 | `dance_twist` | Twist dance |
| 11 | `play_dead` | Play dead + twitch |
| 12 | `spin` | Spin in place |
| 13 | `stretch` | Front and back stretch |
| 14 | `moonwalk` | Moonwalk backwards |
| 15 | `wiggle_butt` | Butt wiggle |

### High-Difficulty (6)
| # | Name | What it does |
|---|---|---|
| 16 | `gallop` | Full-speed quadrupedal gallop (4-phase front-rear coordination) |
| 17 | `high_jump` | Tall jump (5-phase deep squat + explosive push) |
| 18 | `vault` | Obstacle vault (run-up + airborne pike + forward landing) |
| 19 | `backflip` | Backflip attempt (rear-priority push generates rotational moment) |
| 20 | `handstand` | Handstand, holds for 0.6 s |
| 21 | `side_roll` | Lateral barrel roll |

### Extreme (5) — **new**
| # | Name | What it does |
|---|---|---|
| 22 | `continuous_backflip` | Chain N backflips back-to-back, no recovery between |
| 23 | `spin_360_air` | Vertical leap with mid-air 360° rotation around Y axis |
| 24 | `biped_walk` | Stand on hind legs, front legs tucked, walk forward |
| 25 | `hurdle_jump` | Running approach + extra-tall vault (uses `gallop()` as approach) |
| 26 | `stair_climb` | Climb N stairs (front legs up first → pull rears up) |

---

## 🏗️ Repo structure

```
robotdog/
├── viz/
│   ├── index.html          # Browser Three.js viz (~40 KB)
│   └── go2_assets/         # 16 OBJ mesh files (~28 MB)
│
├── python/
│   ├── go2_motion_library.py     # 25 motion primitives, ~700 LOC
│   ├── go2_windows_runner.py     # Direct MuJoCo viewer, no SDK
│   ├── demo_freestyle.py         # 6-act showcase routine
│   ├── demo_extreme.py           # 5 extreme motions
│   └── requirements.txt
│
├── scripts/
│   └── serve.sh            # Tiny http server helper
│
├── README.md  · LICENSE  · .gitignore
└── Started.png             # Hero screenshot
```

---

## 📸 More screenshots

> 🚧 Coming soon — drop more screenshots in `docs/screenshots/`.

| | | |
|---|---|---|
| ![hero](Started.png) | _backflip_ | _gallop_ |
| _hurdle jump_ | _stair climb_ | _biped walk_ |

---

## ⚠️ Disclaimer

- This is a **kinematic playback** demo. Motions are open-loop joint-angle sequences interpolated via smoothstep. No physics-based balance controller, no RL policy, no SDK — what you see in the browser is the intended motion, not necessarily what a real Go2 would survive doing.
- For closed-loop physics on a real Unitree Go2 over DDS, port the motion library to use `unitree_sdk2py` (the original `Go2MotionController` class is designed for that).

---

## 🎓 Acknowledgments

- [Unitree Robotics](https://www.unitree.com/) — Go2 mesh assets (in `viz/go2_assets/`)
- [DeepMind MuJoCo](https://mujoco.org/) — physics + viewer
- [Three.js](https://threejs.org/) — browser 3D rendering

MIT License — see [LICENSE](./LICENSE).

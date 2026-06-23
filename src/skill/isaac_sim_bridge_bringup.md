# Isaac Sim ↔ rokae_single bridge — bring-up debugging notes

Getting `src/sim/rokae_isaaclab_bridge.py` to run end-to-end (Isaac Lab 4.5 / Isaac Sim 4.5,
dual RTX 4090, Ubuntu 22.04) hit **four sequential blockers**. Each one masks the next, so fix
them in order. The final working run command and the code that fixes #3 are at the bottom.

Symptom you start with: `./isaaclab.sh -p .../rokae_isaaclab_bridge.py --headless --test_steps 100`
→ `Failed to create any GPU devices, including an attempt with compatibility mode`, then hangs.

---

## 1. "Failed to create any GPU devices" — duplicate NVIDIA Vulkan ICD (NOT a driver fault)

`nvidia-smi`, `vulkaninfo`, `glxinfo` are all fine, yet Kit refuses every GPU. Root cause: two
`nvidia_icd.json` files both point at `libGLX_nvidia.so.0`, so each physical GPU is enumerated
twice. Kit's `gpu.foundation.plugin` logs *"Multiple Installable Client Drivers (ICDs) are found
for the same GPU"* and activates none (the GPU table's `Active` column is empty), then the process
spins at 100% CPU. **That hang once destabilized the X/gdm session and logged the desktop out.**

- KEEP `/usr/share/vulkan/icd.d/nvidia_icd.json` (owned by pkg `libnvidia-gl-580`)
- DELETE `/etc/vulkan/icd.d/nvidia_icd.json` (NOT package-owned — a stale manual leftover)

It broke after an Apr driver bump (580.95 → 580.159.03) that added the `/usr/share` ICD on top of
the old `/etc` one (worked in Jan, failed in Jun).

**Fix (permanent):** `sudo mv /etc/vulkan/icd.d/nvidia_icd.json /etc/vulkan/icd.d/nvidia_icd.json.disabled`
**Fix (no sudo, per-run):** prefix with `VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json`
Verify: `vulkaninfo | grep -c "deviceName.*RTX 4090"` should be **2**, not 4.

---

## 2. Segfault on `import warp` — a ROS-sourced shell poisons Isaac's Python

After #1, startup segfaults inside `omni.warp.core` builtins, with only `numpy.*` C-extensions in
the fault's module list. Cause: `~/.bashrc` runs `source /opt/ros/humble/setup.bash`, which puts
ROS Humble's site-packages on `PYTHONPATH`. Isaac's bundled Python 3.10 then imports **ROS's numpy**
(different ABI) → warp's numpy call segfaults.

**Rule: never launch Isaac Sim from a ROS-sourced shell.**
**Fix:** run under `env -u PYTHONPATH -u ROS_DISTRO ...` (clears the leak just for that command;
the bridge itself uses shared memory, not ROS, so nothing is lost).

---

## 3. URDF import "Used null prim" → no articulation — `-` is illegal in USD prim names

After #2 it reaches URDF→USD conversion and fails:
```
Invalid prim name 'AR5-5_07L-W4C4A2_base'  →  Used null prim  →  empty USD (492-byte stub)
→ Unresolved reference ...@<defaultPrim>  →  Failed to find an articulation '/World/Robot'
→ AttributeError: 'Articulation' object has no attribute '_data'
```
USD prim names cannot contain `-`. The AR5 URDF names **everything** `AR5-5_07L-W4C4A2_*`. Two
distinct places leak hyphens into prim names:
- **(a) link/joint names** — the importer auto-sanitizes *child* link names (`...link7` →
  `..._link7`, with a warning) but **NOT the root link** `AR5-5_07L-W4C4A2_base`, which hard-fails.
- **(b) mesh-file basenames** — the importer names each geometry prim after the mesh file's
  basename, e.g. `AR5-5_07L-W4C4A2_base.stl` → prim `AR5-5_07L-W4C4A2_base` (still hyphenated).
  Fixing (a) alone is NOT enough — you'll still hit the exact same `Invalid prim name` on the mesh.

Tell-tale of success vs failure: the generated `configuration/..._base.usd` is **492 bytes** when
broken vs **~16 MB** (real geometry) when the import actually works.

**Fix (in `rokae_isaaclab_bridge.py`, `_sanitize_urdf_for_usd()`):** before conversion, write a
sibling `.isaac_*.urdf` that
1. replaces `-`→`_` inside every `name="..."` and parent/child `link="..."` value, and
2. repoints every mesh `filename="..."` at an absolute, hyphen-free **symlink** (created under
   `urdf/.isaac_meshes/`) to the real `.stl` — the on-disk `.stl` files keep their hyphenated
   names; only the basename the importer sees is sanitized. (Resolves `package://<pkg>/...` to the
   URDF's grandparent dir.)
Also set `JOINT_PREFIX = "AR5_5_07L_W4C4A2_joint_"` (underscores) so joint lookups match the
sanitized USD. Do **not** edit the original URDF (RViz/MoveIt and the real driver may depend on it).

---

## 4. EXIT=0 but no `[bridge]` output — Isaac's hard exit drops buffered stdout

The run succeeds (USD built, `test_steps` reached) but with stdout redirected to a file you see
nothing from the script's `print()` calls, because `simulation_app.close()` hard-exits and never
flushes Python's block-buffered stdout. **Not a failure** — add `PYTHONUNBUFFERED=1` to see the
`[bridge] ... self-test OK` lines live.

---

## Working run command (all four fixes applied)

```bash
cd /home/zj/IsaacLab
env -u PYTHONPATH -u ROS_DISTRO PYTHONUNBUFFERED=1 \
  timeout --kill-after=15 220 \
  ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py \
  --headless --test_steps 100
```
The `timeout --kill-after` is a safety net: if a run ever wedges (see #1), it is force-killed
instead of spinning at 100% CPU and risking another desktop logout.

Expected tail on success:
```
[bridge] sim joint order: ['AR5_5_07L_W4C4A2_joint_1', ... , 'AR5_5_07L_W4C4A2_joint_7']
[bridge] shm created (armIn/out, gripperIn/out) at HOME. Driving sim from shmArmIn now.
[bridge] test_steps=100 reached — self-test OK, exiting.
```

If a run ever hangs, clean it up from another terminal:
`pkill -9 -f rokae_isaaclab_bridge; pkill -9 -f "_isaac_sim/kit/python"`

### Non-fatal warnings you can ignore
- `No mass specified for link world` (the fixed-base root link)
- extra URDF joints `xmate_joint_*` / `joint_8` — the bridge maps joints by name, so the 7 arm
  joints are found regardless.

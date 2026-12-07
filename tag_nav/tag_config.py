"""Settings for flying from the camera's AprilTag pose. Edit here after tag_compare.py.

Frames
  Tag frame (what the camera sends, PROTOCOL.md): X = tag's right edge, Y = tag's top
  edge, Z = up out of the tag. Yaw = from tag +Y to the image-up direction, CCW from above +.
  Controller frame (what HoldController expects, same conventions as Motive in
  mocap_hold.py): x, z = floor, y = up; heading 0 = nose along +z, CCW from above +,
  nose = (sin h, cos h), so +x is 90 deg CCW of +z (= tag -X).
  => x = -X, z = Y, height = Z, heading = yaw (+ the mount offsets below).
  The origin is the tag, so "hover over the pad" is simply target (0, H, 0).
"""

# ---------------------------------------------------------------- which tag
TAG_ID = 0                  # landing-pad tag; None = accept any id
MIN_QUALITY = 0             # drop detections whose decision margin is below this

# ---------------------------------------------------------------- sign fixes
# If tag_compare.py reports a mirrored axis or reversed yaw, flip the matching sign here
# (or ask the camera side to fix it at the source).
SIGN_X = 1
SIGN_Y = 1
SIGN_YAW = 1

# ---------------------------------------------------------------- camera mount
CAM_YAW_OFFSET_DEG = 0.0    # drone nose = image-up rotated CCW (from above) by this
CAM_FWD_M = 0.0             # camera lens ahead of the drone centre (m)
CAM_RIGHT_M = 0.0           # ...to the right of it
CAM_DOWN_M = 0.0            # ...below it (drone height = camera height + this)

# ---------------------------------------------------------------- tag on the pad (mocap safety net)
# How the tag sits relative to the landing_pad rigid body, from tag_compare.py ("rotation",
# "tag centre"). Until set (None), tag_hold.py can only compare the DISTANCE from the pad,
# which can't see a mirrored axis or a rotation. Once set it compares full positions.
PAD_TAG_ROT_DEG = None      # e.g. +12.0
PAD_TAG_OFFSET_M = (0.0, 0.0)   # tag centre in the pad frame (x, z)

# ---------------------------------------------------------------- freshness
TAG_FRESH_S = 0.15          # measurement younger than this = fresh (30 Hz + ~60 ms latency)
TAG_COAST_S = 0.50          # gaps up to this are coasted (level, hover throttle); longer -> fallback

# ---------------------------------------------------------------- estimator
# alpha-beta filter per axis on the (noisy, 30 Hz) camera position. Horizontal and height
# want different settings (sim/tag_sim.py --sweep): horizontal is happiest heavily smoothed,
# while the height loop needs a quicker velocity estimate for its damping.
ALPHA_XY = 0.2              # position correction per measurement (1 = trust each frame fully)
BETA_XY = 0.05              # velocity correction per measurement
ALPHA_H = 0.3
BETA_H = 0.12
LEAD = 0.0                  # predict this fraction of the measurement age forward (latency
                            # compensation); the sim showed no gain, and it amplifies noise

# ---------------------------------------------------------------- controller gains
# HoldController (mocap_hold.py) was tuned on clean 120 Hz mocap. With the camera's noise its
# damping term mostly amplifies noise; the sim's best horizontal damping is ~0.6x.
KD_XY = 5.6                 # mocap_hold.KD_XY is 9.4; tag_hold.py and the sim override it

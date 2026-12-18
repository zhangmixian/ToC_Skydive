# xw5800_bridge vendored math

`hand_model.py`, `joint_bounds.py`, `pose_math.py` and `safety.py` are read-only copies
from the XW5800 bridge used by the panel. `live_backend.py` verifies their SHA-256
digests at startup before importing them.

| file | sha256 |
|---|---|
| `hand_model.py` | `78219506e0f534efc860313304215943c124c22f26e760f86a0dddfe4348d76e` |
| `joint_bounds.py` | `91e99d6d43f2b8aaf2b88de829fe63aecd86d147e3abd509a6a400a6132c5307` |
| `safety.py` | `c37526e9a91af23f1851629e4536504693e9d88aa64ab85846d34ab833d6b645` |
| `pose_math.py` | `ad5cb601e8ad8c472a9839e9001b7a37d97cca69c68d6669f9c9aecfc80325f3` |

Source: `openpi-drawer` release `c8808afb` (`examples/xw5800_bridge/`).
Do not edit these files without updating `live_backend.PINNED` and this table together.

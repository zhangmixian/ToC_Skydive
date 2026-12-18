"""hand_model.py: the G3 hand's physical fingers, the vector's four slots and the names each software generation
publishes -- the one source every client (bridge, TUI, hand page) reads.

Physical, from the URDF `robot_descriptions/xw5800_2c` (`g3_left/g3_left.urdf`, `origin/main` 9da0204; a copy of the
earlier 3868f31 is at ~/xw5800-prep/ref/xw5800_2c_urdf); the hand hangs off `base_link`:

    base_link -- l41                       (thumb: one link, `thumb_base_joint`)
              -- l31 -- l32                (index: `index_mcp_joint`, `index_pip_joint` -- base, then tip)
              -- l11 -- l12 -- l13         (middle: `middle_proximal_joint`, `middle_distal_joint`, ...; l12 is passive)
              -- l21 -- l22                (middle drive chain)

The four driven joints are the thumb (`l41j`), the index base (`l31j`) and tip (`l32j`), and the middle (`l11j`).

The vector (recordings, checkpoints, `observation.state` and actions) has four slots, in this physical order:

    SLOTS = ("thumb", "index_tip", "index_base", "middle")

i.e. `[thumb, index tip, index base, middle]`. Every client keeps this order; only the names on the wire differ
between software generations.

Two generations publish the same four joint names on different actuators (measured on the robot; the same set of
names, a different meaning per name -- so a name alone does not say which finger it drives):

    "legacy"  control <= 0.5.15 / motion <= 0.6.13 -- actuator order (l11j, l31j, l32j, l41j):
              `l11j` sits on the thumb slot and `l41j` on the middle slot (the name says the opposite finger).
    "current" control >= 0.5.16 / motion >= 0.6.14 (OTA 0.10.4) -- actuator order (l41j, l32j, l31j, l11j):
              every name drives the finger the URDF gives it (l41j thumb, l31j index base, l32j index tip, l11j
              middle).

What settles the generation is the ORDER the robot publishes the four names in (the actuator order above), never
the name prefix: the prefix is `hand_<side>_` on the car and `<side>_g3_` from control 0.5.11, and both generations
share the `<side>_g3_` one. `naming_of` reads that sequence; a set or a lone name is refused (None), because guessing
here moves a different finger.

Names on the wire, one row per style (both generations use one style):
- "car" : `hand_<side>_<joint>`  e.g. hand_left_l11j  (motion 0.6.4 / control 0.5.7, the car, 2026-12-08)
- "main": `<side>_g3_<joint>`    e.g. left_g3_l11j    (motion >= 0.6.7 / control >= 0.5.11)
"""

from __future__ import annotations

SIDES = ("left", "right")

# The URDF's links; the four driven ones and the joints that move them (semantic joint names as in origin/main).
LINKS = ("base_link", "l11", "l12", "l13", "l21", "l22", "l31", "l32", "l41")
JOINTS = {
    "l11": "middle_proximal_joint",
    "l12": "middle_distal_joint",
    "l13": "middle_barrel_joint",
    "l21": "middle_drive_joint",
    "l22": "middle_drive_tip_joint",
    "l31": "index_mcp_joint",
    "l32": "index_pip_joint",
    "l41": "thumb_base_joint",
}
DRIVEN = ("l41", "l31", "l32", "l11")  # the four actuators, physical order (thumb, index base, index tip, middle)

# The four slots of the training/state/action vector, physical order. This is the contract recordings and
# checkpoints are in; do not reorder it.
SLOTS = ("thumb", "index_tip", "index_base", "middle")

# The four joints' names in slot order, per software generation (both sequences list the same slots).
ORDERS = {
    "legacy": ("l11j", "l31j", "l32j", "l41j"),
    "current": ("l41j", "l32j", "l31j", "l11j"),
}
ORDER_DEFAULT = "legacy"  # the car's generation, until one is read off the robot

PUBLISHED = {"car": "hand_{side}_{joint}", "main": "{side}_g3_{joint}"}
STYLE_DEFAULT = "car"

# `hand_tune.grip_hand`'s order is the controller's: thumb, middle, index base, index tip = slots 0, 3, 2, 1
# (motion 0.6.14 hand_tune.hpp kGripJoints spells it l41j l11j l31j l32j in the current generation). The same
# permutation in both generations; the names differ, the slots do not.
GRIP_SLOTS = (0, 3, 2, 1)
GRIP_ORDERS = {
    "legacy": ("l11j", "l41j", "l32j", "l31j"),  # motion <= 0.6.9 kLegacyGripJoints09
    "current": ("l41j", "l11j", "l31j", "l32j"),  # motion >= 0.6.14 kGripJoints
}

# Backward-compatible names (the legacy generation, in slot order); prefer `names(side, style, order)`.
MODEL_ORDER = ORDERS[ORDER_DEFAULT]
GRIP_ORDER = GRIP_ORDERS["current"]


def hand_unavailable(status: str, side: str) -> str | None:
    """Control can be ready with both hands degraded. Check the requested hand independently."""
    fields = dict(part.split("=", 1) for part in status.split() if "=" in part)
    # Control may already report homed on provisional zeros. During either hand's job the entire port
    # is inactive (hardware=activating on 0.5.20), even while the summary still shows the previous job.
    job = fields.get("hand_home", "")
    if job:
        owner, _, result = job.partition(":")
        phase = result.partition(":")[0]
        if phase not in ("succeeded", "failed") or (owner == side and phase == "failed"):
            return f"{side} hand unavailable: hand_home={job}"
    if "hardware" in fields:
        return f"{side} hand unavailable: Control hardware={fields['hardware']}"
    hands = fields.get("hands", "")
    homing = next((s for s in fields.get("hand_homing", "").split(";") if s.startswith(f"{side}:")), "")
    required = fields.get("hand_homing_required", "")
    # Earlier builds report hands without the detailed homing fields.
    if (
        f"{side}:ok" in hands.split(",")
        and side not in required.split(",")
        and (not homing or homing.split(",", 1)[0] == f"{side}:homed")
    ):
        return None
    details = " ".join(part for part in status.split() if part.startswith(("hands=", "hand_")))
    return f"{side} hand unavailable: {details or 'Control did not report hands'}"


def names(side: str, style: str | None = None, order: str | None = None) -> tuple[str, ...]:
    """The four hand joints' published names, in SLOTS order, for a style and a generation."""
    row = PUBLISHED[style or STYLE_DEFAULT]
    return tuple(row.format(side=side, joint=joint) for joint in ORDERS[order or ORDER_DEFAULT])


def joint_of(name: str) -> str | None:
    """The joint a published name carries ("l11j"), or None if it is not one of the four (either style)."""
    for row in PUBLISHED.values():
        for side in SIDES:
            for joint in ORDERS["current"]:
                if name == row.format(side=side, joint=joint):
                    return joint
    return None


def naming_of(published_names) -> tuple[str, str] | None:
    """(style, generation) of a message's hand joint names, read from the sequence they arrive in; None when no
    side carries its whole four, or their order is neither generation's -- a caller that gets None must not send
    the hand.

    A flat joint state carries both sides (and the arm, the torso): each side's four are taken in order, and one
    side's sequence settles the naming. The prefix only gives the style; the order gives the generation, because
    the same names mean other fingers before control 0.5.16."""
    hand = [name for name in published_names if joint_of(name)]
    for side in SIDES:
        for style, row in PUBLISHED.items():
            wanted = {row.format(side=side, joint=joint) for joint in ORDERS["current"]}
            sequence = tuple(joint_of(name) for name in hand if name in wanted)
            if len(sequence) != 4:
                continue
            orders = [order for order, slots in ORDERS.items() if sequence == slots]
            if len(orders) == 1:
                return style, orders[0]
    return None


def index_of(name: str, order: str | None = None) -> int | None:
    """A published name's slot index, or None."""
    joint = joint_of(name)
    if joint is None:
        return None
    slots = ORDERS[order or ORDER_DEFAULT]
    return slots.index(joint) if joint in slots else None


def reorder(values, order=None) -> list[float]:
    """Values given in `order` (a sequence of joint names in slot order) as a list in SLOTS order."""
    slots = ORDERS[order or ORDER_DEFAULT]
    by_name = dict(zip(slots, [float(v) for v in values], strict=True))
    return [by_name[joint] for joint in slots]


def values_in_slots(positions: dict, side: str, style: str, order: str) -> list[float]:
    """A joint-state dict's four hand values in SLOTS order, for a style and generation read off the robot."""
    return [float(positions[name]) for name in names(side, style, order)]


def grip_to_slots(values) -> list[float]:
    """`hand_tune.grip_hand`'s four values (controller order) in SLOTS order."""
    out = [0.0] * 4
    for position, slot in enumerate(GRIP_SLOTS):
        out[slot] = float(values[position])
    return out


def slots_to_grip(values) -> list[float]:
    """SLOTS values in `hand_tune.grip_hand`'s controller order."""
    return [float(values[slot]) for slot in GRIP_SLOTS]


# The old names, kept for callers that have not moved to the slot vocabulary.
grip_to_model = grip_to_slots
model_to_grip = slots_to_grip

"""Rig constants for the pendulum test stand, SI units throughout."""

G = 9.81

ARM_LENGTH = 0.350            # axis to end of extrusion
WEIGHT_OFFSET = 0.030         # mount bottom to weight centre
ARM_MASS = 0.210              # extrusion + triangular plates + screws
ARM_COM = 0.120
ARM_INERTIA = 0.0052          # still an estimate, about the axis
MOUNT_MASS = 0.042            # weight mount + cap, sits at weight radius

WEIGHTS = {"3lbs": dict(mass=1.395, radius=0.065),
           "5lbs": dict(mass=2.227, radius=0.070)}

WEIGHT_OWN_INERTIA_FACTOR = 0.5   # confirmed: disc face square to the axis
                                  # 3 lb: 0.0029 kg.m^2, 5 lb: 0.0055 kg.m^2

DATASHEET_ARMATURE = 0.0      # not published; baseline is "no armature"


def load_properties(config_name):
    """Return (M, l_com, J_load) for a config name like "5lbs_160mm".

    The weight disc and its mount sit at radius r from the hinge axis; a
    longer spacer bar moves them closer to the axis. The motor mount is on
    the axis and contributes nothing. The arm's inertia constant is already
    taken about the axis, so it gets no parallel-axis term.
    """
    weight_name, bar_name = config_name.split("_")
    bar = float(bar_name.removesuffix("mm")) / 1000.0
    weight = WEIGHTS[weight_name]

    r = ARM_LENGTH - bar - WEIGHT_OFFSET

    # Total mass and first moment (M * l_com) about the axis.
    M = ARM_MASS + MOUNT_MASS + weight["mass"]
    first_moment = ARM_MASS * ARM_COM + (MOUNT_MASS + weight["mass"]) * r
    l_com = first_moment / M

    # Second moment about the axis: point-mass terms plus each part's own
    # inertia about its own centre (disc: factor * m * radius^2).
    J_load = (ARM_INERTIA
              + (MOUNT_MASS + weight["mass"]) * r**2
              + WEIGHT_OWN_INERTIA_FACTOR * weight["mass"] * weight["radius"]**2)

    return M, l_com, J_load

"""Project entry point to the firmware-specific official PiPER-L SDK."""
from scripts.piperl.deployment import load_driver_config


def create_piper_l(*, firmware_profile: str, channel: str | None = None,
                   interface: str = "socketcan", **sdk_options):
    """Build the native driver. Connection and enable are explicit caller operations.

    All native methods, options, units and return values belong to the selected
    SDK profile. sdk_options are passed to the official configuration builder.
    """
    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

    if channel is None:
        channel = load_driver_config()["can_port"]
    config = create_agx_arm_config(
        robot=ArmModel.PIPER_L, firmeware_version=firmware_profile,
        interface=interface, channel=channel, **sdk_options,
    )
    return AgxArmFactory.create_arm(config)


def send_mit_reference(arm, position, velocity, kp, kd):
    """Validate the entire group before the first of six single-axis SDK writes."""
    import numpy as np

    values = np.asarray([position, velocity, kp, kd], dtype=float)
    if values.shape != (4, 6) or not np.isfinite(values).all():
        raise ValueError("MIT requires four finite six-axis vectors")
    if np.any(values[2:] <= 0) or np.any(values[2] > 500) or np.any(values[3] > 5):
        raise ValueError("MIT gains outside positive firmware ranges")
    for joint, (q, v, stiffness, damping) in enumerate(values.T, start=1):
        arm.move_mit(joint, float(q), float(v), float(stiffness), float(damping), 0.)

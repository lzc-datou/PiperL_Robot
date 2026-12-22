"""Standoff along the selected sleeve axis and fixed observation envelopes, in metres."""

from scipy.spatial.transform import Rotation

ENDPOINT_MM = 10
GAP = ENDPOINT_MM / 1000
HOLD_SECONDS = 2.0
PADDING = 0.003
FRONT_EXTENT = 0.006
BACK_EXTENT = 0.024
RADIUS = 0.024


def mouth(view, origin):
    return view.surface - origin[:3, 2] * GAP


def envelope(index, view, origin):
    """Use the same conservative surface envelope in both modes, without a fitted axis."""
    rotation = origin[:3, :3]
    center = view.surface + rotation[:, 2] * ((BACK_EXTENT - FRONT_EXTENT) / 2)
    return dict(
        id=f'bud_{index}',
        shape='cylinder',
        dimensions_m=[FRONT_EXTENT + BACK_EXTENT, RADIUS],
        frame_id='base_link',
        position_m=center.tolist(),
        orientation_xyzw=Rotation.from_matrix(rotation).as_quat().tolist(),
    )

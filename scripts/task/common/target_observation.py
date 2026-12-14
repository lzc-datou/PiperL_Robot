"""Serializable target observation shared by tracking and static board visits."""


def base_observation(target_id, stamp, center, normal=None):
    return dict(target_id=target_id, source_stamp=float(stamp), frame_id='base_link',
                center_m=center.tolist(), normal=None if normal is None else normal.tolist())

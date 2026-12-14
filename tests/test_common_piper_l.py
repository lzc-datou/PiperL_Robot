"""Exercise the common entry with the installed official SDK, without hardware."""
from uuid import uuid4

import can
import pytest
from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config

from scripts.task.common import create_piper_l


@pytest.mark.parametrize('profile', [PiperFW.DEFAULT, PiperFW.V183, PiperFW.V188, PiperFW.V189])
def test_exposes_native_firmware_driver(profile):
    channel = uuid4().hex
    cfg = create_agx_arm_config(robot=ArmModel.PIPER_L, firmeware_version=profile,
                                interface="virtual", channel=channel)
    arm = create_piper_l(firmware_profile=profile, interface="virtual", channel=channel)
    assert type(arm) is AgxArmFactory.load_class(cfg)


def test_velocity_frame_and_acceleration_timeout():
    channel = uuid4().hex
    with can.Bus(interface='virtual', channel=channel) as observer:
        arm = create_piper_l(firmware_profile=PiperFW.V188, interface='virtual', channel=channel)
        assert observer.recv(.02) is None
        arm.connect()
        try:
            arm.move_cpv_vel(1, .05)
            assert arm.set_cpv_acc(1, .4, timeout=.1) is False
            assert arm.set_cpv_dcc(1, .4, timeout=.1) is False
            fields = {}
            while (frame := observer.recv(.02)) is not None:
                if frame.arbitration_id == 0x181 and frame.data[0] == ord('w'):
                    fields[bytes(frame.data[1:3])] = bytes(frame.data[4:])
            assert set(fields) >= {b'sp', b'ac', b'dc'}
        finally:
            arm.disconnect()

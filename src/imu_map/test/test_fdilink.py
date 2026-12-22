"""Check recorded-format bytes independently of the ROS transport and serial hardware."""

from unittest.mock import Mock, patch

from imu_map.imu_map import ImuPublisher
import pytest
import rclpy


# Fixed FDILink examples, with checksums computed separately from the driver.
IMU = bytes.fromhex(
    'fc40380157ebe80000000000000000000000000000c03f000000c0c3f51c4100'
    '00000000000000000000000000b84100007a440000c8412d01000000000000fd')
AHRS = bytes.fromhex(
    'fc4130018aa6bfcdcccc3dcdcc4cbe9a99993e000000000000000000000000'
    '0000003f0000003f000000bf0000003f2e01000000000000fd')


@pytest.fixture
def driver(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(args=['--ros-args', '-r', '__ns:=/imu_test'])
    try:
        with patch('imu_map.imu_map.serial.Serial'):
            node = ImuPublisher()
        node.pub = Mock()
        try:
            yield node
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_partial_input_and_order(driver):
    driver.buf.extend(AHRS + IMU[:12])
    driver.parse()
    assert driver.good_ahrs == 1 and driver.good_imu == 0
    assert driver.buf == IMU[:12]
    driver.pub.publish.assert_not_called()
    driver.buf.extend(IMU[12:] + AHRS)
    driver.parse()
    driver.pub.publish.assert_called_once()
    msg = driver.pub.publish.call_args.args[0]
    assert msg.header.frame_id == 'imu_link'
    assert msg.header.stamp.sec > 0
    a, w, q = msg.linear_acceleration, msg.angular_velocity, msg.orientation
    assert (a.x, a.y, a.z) == pytest.approx((1.5, -2., 9.81))
    assert (w.x, w.y, w.z) == pytest.approx((.1, -.2, .3))
    assert (q.w, q.x, q.y, q.z) == (.5, .5, -.5, .5)


@pytest.mark.parametrize('index', [4, 5, 10, -1])
def test_corrupted_ahrs_then_resync(driver, index):
    broken = bytearray(AHRS)
    broken[index] ^= 1
    driver.buf.extend(b'noise' + IMU + broken + AHRS)
    driver.parse()
    assert driver.bad == 1 and driver.good_ahrs == 1
    assert not driver.buf
    driver.pub.publish.assert_called_once()

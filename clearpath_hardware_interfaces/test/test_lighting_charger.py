import os
import subprocess
import tempfile
import time
import uuid

from clearpath_platform_msgs.msg import Power
from diagnostic_msgs.msg import DiagnosticArray
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState


@pytest.fixture(scope='module')
def lighting():
    namespace = f'lighting_test_{uuid.uuid4().hex}'
    with tempfile.TemporaryFile(mode='w+') as output:
        process = subprocess.Popen(
            [
                os.environ['LIGHTING_NODE_BINARY'],
                '--ros-args',
                '-r', f'__ns:=/{namespace}',
                '-r', f'/diagnostics:=/{namespace}/diagnostics',
                '-p', 'platform:=a300',
            ],
            stdout=output,
            stderr=subprocess.STDOUT,
        )
        try:
            rclpy.init()
            try:
                node = rclpy.create_node('test_lighting_charger', namespace=namespace)
                try:
                    power_pub = node.create_publisher(
                        Power, 'platform/mcu/status/power', qos_profile_sensor_data)
                    battery_pub = node.create_publisher(
                        BatteryState, 'platform/bms/state', qos_profile_sensor_data)
                    messages = []

                    def diagnostics_callback(msg):
                        messages.extend(
                            status.message for status in msg.status
                            if status.name.endswith('Light Status'))

                    node.create_subscription(
                        DiagnosticArray, 'diagnostics', diagnostics_callback, 10)
                    yield node, process, output, power_pub, battery_pub, messages
                finally:
                    node.destroy_node()
            finally:
                rclpy.shutdown()
        finally:
            if process.poll() is None:
                process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


@pytest.mark.parametrize('status', [
    BatteryState.POWER_SUPPLY_STATUS_FULL,
    BatteryState.POWER_SUPPLY_STATUS_CHARGING,
])
@pytest.mark.parametrize('charger', [-1, 0, 1])
@pytest.mark.parametrize('shore', [0, 1])
def test_charger_lighting_state(lighting, status, charger, shore):
    node, process, output, power_pub, battery_pub, messages = lighting
    power = Power()
    power.charger_connected = charger
    power.shore_power_connected = shore
    battery = BatteryState()
    battery.power_supply_status = status
    battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
    battery.percentage = 0.8

    if charger != 1:
        expected = 'Shore Power' if shore else 'Idle'
    elif status == BatteryState.POWER_SUPPLY_STATUS_FULL:
        expected = 'Shore and Charged' if shore else 'Charged'
    else:
        expected = 'Shore and Charging' if shore else 'Charging'

    start = time.monotonic()
    deadline = start + 5.0
    settled = False
    messages.clear()
    while time.monotonic() < deadline and process.poll() is None:
        power_pub.publish(power)
        battery_pub.publish(battery)
        rclpy.spin_once(node, timeout_sec=0.1)
        if not settled and time.monotonic() - start > 0.6:
            messages.clear()
            settled = True
        elif settled and messages.count(f'State: {expected}') >= 2:
            return

    output.seek(0)
    pytest.fail(
        f'Expected State: {expected}, received {messages}; '
        f'lighting node output:\n{output.read()}'
    )

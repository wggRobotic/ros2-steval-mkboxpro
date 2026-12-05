# pyright: reportMissingImports=false
"""ROS 2 IMU publisher for STEVAL-MKBOXPRO inertial data."""
# def main():
#     import sys
#     print(sys.path)

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from stdatalog_core.HSD_link.HSDLink import HSDLink
from stdatalog_pnpl.DTDL.device_template_manager import ComponentType
from steval_mkboxpro.stdatalog_sensors_streaming_common import (
    DataClass,
    LogController,
    resolve_serial_port,
    resolve_serial_timeout,
    uses_serial_transport,
)


DEFAULT_ACQUISITION_FOLDER = "./ros2_streaming"
DEFAULT_DEV_COM_TYPE = "st_hsd"
DEFAULT_DEVICE_ID = 0
DEFAULT_TOPIC = "imu/data"
DEFAULT_FRAME_ID = "imu_link"
DEFAULT_ACCEL_COMPONENT = ""
DEFAULT_GYRO_COMPONENT = ""
DEFAULT_SHOW_PACKET_LOSS_WARNINGS = True
DEFAULT_COM_SPEED = 1843200
DEFAULT_LINEAR_ACCEL_SCALE = 9.80665
DEFAULT_ANGULAR_VELOCITY_SCALE = math.pi / 180.0


def _select_component_name(
    components: Iterable[Tuple[str, dict]],
    preferred_name: str,
    kind: str,
) -> Optional[str]:
    preferred_name = preferred_name.strip().lower()
    for comp_name, _ in components:
        if preferred_name and comp_name.lower() == preferred_name:
            return comp_name

    candidates = []
    for comp_name, _ in components:
        lowered = comp_name.lower()
        if kind == "acc" and "acc" in lowered:
            candidates.append(comp_name)
        elif kind == "gyro" and "gyro" in lowered:
            candidates.append(comp_name)

    if candidates:
        return candidates[0]
    return None


def _decoded_samples(decoded_data: Any) -> np.ndarray:
    if isinstance(decoded_data, dict):
        ordered_values = [np.asarray(decoded_data[key], dtype=float).reshape(-1) for key in sorted(decoded_data)]
        if not ordered_values:
            return np.empty((0, 0), dtype=float)
        sample_count = min(value.size for value in ordered_values)
        if sample_count == 0:
            return np.empty((0, 0), dtype=float)
        return np.stack([value[:sample_count] for value in ordered_values], axis=1)

    array_data = np.asarray(decoded_data, dtype=float)
    if array_data.size == 0:
        return np.empty((0, 0), dtype=float)
    if array_data.ndim == 1:
        return array_data.reshape(1, -1)
    return array_data


class StevalMkBoxProImuNode(Node):
    def __init__(self) -> None:
        super().__init__("steval_mkboxpro_imu_publisher")

        self.declare_parameter("acquisition_folder", DEFAULT_ACQUISITION_FOLDER)
        self.declare_parameter("dev_com_type", DEFAULT_DEV_COM_TYPE)
        self.declare_parameter("device_id", DEFAULT_DEVICE_ID)
        self.declare_parameter("topic", DEFAULT_TOPIC)
        self.declare_parameter("frame_id", DEFAULT_FRAME_ID)
        self.declare_parameter("accelerometer_component", DEFAULT_ACCEL_COMPONENT)
        self.declare_parameter("gyroscope_component", DEFAULT_GYRO_COMPONENT)
        self.declare_parameter("com_port", "")
        self.declare_parameter("com_speed", DEFAULT_COM_SPEED)
        self.declare_parameter("timeout", 1.0)
        self.declare_parameter("show_packet_loss_warnings", DEFAULT_SHOW_PACKET_LOSS_WARNINGS)
        self.declare_parameter("linear_acceleration_scale", DEFAULT_LINEAR_ACCEL_SCALE)
        self.declare_parameter("angular_velocity_scale", DEFAULT_ANGULAR_VELOCITY_SCALE)

        topic = self.get_parameter("topic").get_parameter_value().string_value
        self._publisher = self.create_publisher(Imu, topic, 10)

        self._frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        self._device_id = int(self.get_parameter("device_id").value)
        self._acquisition_folder = self.get_parameter("acquisition_folder").value
        self._dev_com_type = self.get_parameter("dev_com_type").value
        self._preferred_acc_component = self.get_parameter("accelerometer_component").value
        self._preferred_gyro_component = self.get_parameter("gyroscope_component").value
        self._com_port = self.get_parameter("com_port").value
        self._com_speed = int(self.get_parameter("com_speed").value)
        self._timeout = float(self.get_parameter("timeout").value)
        self._show_packet_loss_warnings = bool(
            self.get_parameter("show_packet_loss_warnings").value
        )
        self._linear_acceleration_scale = float(
            self.get_parameter("linear_acceleration_scale").value
        )
        self._angular_velocity_scale = float(self.get_parameter("angular_velocity_scale").value)

        self._hsd_link = HSDLink()
        self._hsd = self._hsd_link.create_hsd_link(
            dev_com_type=self._dev_com_type,
            acquisition_folder=self._acquisition_folder,
        )
        if self._hsd is None:
            raise RuntimeError("Failed to create an HSDLink session for the STEVAL-MKBOXPRO board.")

        if uses_serial_transport(self._hsd):
            serial_port = resolve_serial_port(self._com_port or None)
            serial_timeout = resolve_serial_timeout(self._timeout)
            self.get_logger().info(
                f"Opening serial link on {serial_port} at {self._com_speed} baud"
            )
            self._hsd.open(serial_port, self._com_speed, timeout=serial_timeout)

        self._controller = LogController(
            self._hsd,
            self._handle_stream_data,
            self._show_packet_loss_warnings,
        )
        self._latest_accel: Optional[np.ndarray] = None
        self._latest_gyro: Optional[np.ndarray] = None
        self._selected_acc_component: Optional[str] = None
        self._selected_gyro_component: Optional[str] = None
        self._stream_started = False

    def _resolve_component_selection(self) -> None:
        status = self._hsd.get_device_status(self._device_id)
        device_status = status["devices"][self._device_id]

        enabled_sensors: List[Tuple[str, dict]] = []
        for component in device_status["components"]:
            component_name = next(iter(component))
            component_status = component[component_name]
            if component_status.get("c_type") != ComponentType.SENSOR.value:
                continue
            if not component_status.get("enable", False):
                continue
            enabled_sensors.append((component_name, component_status))

        self._selected_acc_component = _select_component_name(
            enabled_sensors,
            self._preferred_acc_component,
            "acc",
        )
        self._selected_gyro_component = _select_component_name(
            enabled_sensors,
            self._preferred_gyro_component,
            "gyro",
        )

        if self._selected_acc_component is None:
            self.get_logger().warning("No enabled accelerometer component found.")
        else:
            self.get_logger().info(f"Using accelerometer component: {self._selected_acc_component}")

        if self._selected_gyro_component is None:
            self.get_logger().warning("No enabled gyroscope component found.")
        else:
            self.get_logger().info(f"Using gyroscope component: {self._selected_gyro_component}")

    def start(self) -> None:
        if self._stream_started:
            return

        self._resolve_component_selection()
        self._controller.start(device_id=self._device_id)
        self._stream_started = True
        self.get_logger().info(
            f"Publishing IMU data on /{self.get_name()} with topic {self._publisher.topic_name}"
        )

    def stop(self) -> None:
        if not self._stream_started:
            return

        self._controller.stop(device_id=self._device_id)
        self._stream_started = False

    def _publish_imu(self) -> None:
        if self._latest_accel is None or self._latest_gyro is None:
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id

        msg.linear_acceleration.x = float(self._latest_accel[0])
        msg.linear_acceleration.y = float(self._latest_accel[1])
        msg.linear_acceleration.z = float(self._latest_accel[2])

        msg.angular_velocity.x = float(self._latest_gyro[0])
        msg.angular_velocity.y = float(self._latest_gyro[1])
        msg.angular_velocity.z = float(self._latest_gyro[2])

        msg.orientation_covariance[0] = -1.0

        self._publisher.publish(msg)

    def _handle_stream_data(self, data: DataClass) -> None:
        comp_name = data.comp_name

        # Schnell-Filter: Ignoriere Pakete, die nicht zu den gewählten Sensoren gehören
        if comp_name != self._selected_acc_component and comp_name != self._selected_gyro_component:
            return

        batch = _decoded_samples(data.data)
        if batch.size == 0:
            return

        # Nimm direkt die aktuellste Probe aus dem Batch (Vermeidet Puffer-Stau/Lag)
        latest_sample = batch[-1]
        if latest_sample.size < 3:
            return

        vector = latest_sample[:3]

        if comp_name == self._selected_acc_component:
            self._latest_accel = vector * self._linear_acceleration_scale
        elif comp_name == self._selected_gyro_component:
            self._latest_gyro = vector * self._angular_velocity_scale

        # Publiziert genau 1-mal pro eingehendem Datenpaket mit den aktuellsten Werten
        self._publish_imu()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = StevalMkBoxProImuNode()
    try:
        node.start()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
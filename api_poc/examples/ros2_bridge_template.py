"""
Plantilla de Referència per a l'Equip de Software de THEKER Robotics (`theker_wrist_telemetry_node`).

Aquest fitxer demostra com un node de control en ROS 2 (Python `rclpy` o equivalent en `rclcpp` C++)
pot consumir el canal sincronitzat d'ultra-baixa latència `ws://127.0.0.1:8000/ws/telemetry`
i publicar als tòpics estàndard de ROS 2 sense sobrecàrrega de polling HTTP.

NOTA CONTRACTUAL: ZYQORA entrega aquesta plantilla com a guia d'integració; l'acoblament final
amb el controlador de moviment és responsabilitat de l'equip intern de THEKER.
"""
from __future__ import annotations

import asyncio
import json
from typing import Any, Dict

# Si s'executa dins d'un entorn ROS 2 Humble / Jazzy amb rclpy instal·lat:
try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from geometry_msgs.msg import WrenchStamped
    from std_msgs.msg import Bool
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False


def map_telemetry_to_ros2_dicts(sample: Dict[str, Any]) -> Dict[str, Any]:
    """
    Transforma un paquet de `/ws/telemetry` als camps exactes de `sensor_msgs/msg/Imu`
    i `geometry_msgs/msg/WrenchStamped`.
    """
    acc = sample["acceleration"]
    ori = sample["orientation"]
    frc = sample["force"]

    return {
        "header_stamp_ms": sample["timestamp_ms"],
        "frame_id": "theker_wrist_sensor_link",
        "imu_msg": {
            "orientation": ori["quaternion"],
            "angular_velocity": ori["angular_velocity_rad_s"],
            "linear_acceleration": {"x": acc["ax"], "y": acc["ay"], "z": acc["az"]},
        },
        "wrench_msg": {
            "force": {"x": 0.0, "y": 0.0, "z": frc["force_n"]},
            "torque": {"x": 0.0, "y": 0.0, "z": 0.0},
        },
        "impact_alert": acc["high_g"]["impact_detected"],
        "health_status": sample["status"],
    }


async def consume_telemetry_stream(ws_url: str = "ws://127.0.0.1:8000/ws/telemetry", max_messages: int = 10) -> None:
    import websockets

    async with websockets.connect(ws_url) as ws:
        for _ in range(max_messages):
            raw = await ws.recv()
            sample = json.loads(raw)
            mapped = map_telemetry_to_ros2_dicts(sample)
            print(
                f"[ROS2 Bridge] seq={sample['seq']} | "
                f"Fz={mapped['wrench_msg']['force']['z']:.2f} N | "
                f"qw={mapped['imu_msg']['orientation']['qw']:.4f} | "
                f"impact={mapped['impact_alert']} | status={mapped['health_status']}"
            )


if __name__ == "__main__":
    asyncio.run(consume_telemetry_stream())

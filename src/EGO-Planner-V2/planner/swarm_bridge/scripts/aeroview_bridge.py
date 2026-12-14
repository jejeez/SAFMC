#!/usr/bin/env python3
"""
Bridge between ROS and AeroView dashboard (UDP JSON on port 5555).
Runs on each drone to broadcast state to GCS.
"""

import json
import socket
import time
from collections import deque
from typing import Dict, List, Optional, Tuple

import rospy
from mavros_msgs.msg import ExtendedState, State, StatusText
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState


class AeroViewBridge:
    def __init__(self):
        self.drone_id = rospy.get_param("~drone_id", 0)
        self.broadcast_ip = rospy.get_param("~broadcast_ip", "192.168.200.255")
        self.gcs_ip = rospy.get_param("~gcs_ip", "")  # Empty = use broadcast, set IP for unicast
        self.port = 5555
        self.rate_limit = float(rospy.get_param("~rate", 10.0))
        self.odom_topic = rospy.get_param("~odom_topic", "/Odometry_hf")

        # Optional explicit MAVROS topic overrides.
        self.mavros_namespace = rospy.get_param("~mavros_namespace", "")
        self.mavros_state_topic = rospy.get_param("~mavros_state_topic", "")
        self.mavros_extended_state_topic = rospy.get_param("~mavros_extended_state_topic", "")
        self.mavros_battery_topic = rospy.get_param("~mavros_battery_topic", "")
        self.mavros_statustext_topic = rospy.get_param("~mavros_statustext_topic", "")

        # Freshness windows for validity metadata.
        self.mavros_valid_window = float(rospy.get_param("~mavros_valid_window", 4.0))
        self.topic_scan_interval = float(rospy.get_param("~mavros_topic_scan_interval", 2.0))
        self.callback_warn_age_sec = float(rospy.get_param("~callback_warn_age_sec", 15.0))

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        # Odom cache
        self.position = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.velocity = {"x": 0.0, "y": 0.0, "z": 0.0}
        self.orientation = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}

        # MAVROS state cache
        self.armed = False
        self.mode = "UNKNOWN"
        self.connected = False
        self.kill_switch = False
        self.landed_state = 0  # 0=undefined, 1=on_ground, 2=in_air
        self.battery_percent = 0
        self.battery_voltage = 0.0
        self.errors = deque(maxlen=10)  # Last 10 errors

        # Callback timestamps (unix epoch seconds)
        self._state_updated_at = 0.0
        self._battery_updated_at = 0.0
        self._battery_valid = False
        self._state_cb_count = 0
        self._battery_cb_count = 0

        # Dynamic MAVROS subscribers
        self._mavros_subscribers: Dict[str, rospy.Subscriber] = {}
        self._mavros_topics: Dict[str, str] = {}

        rospy.Subscriber(self.odom_topic, Odometry, self.odom_callback, queue_size=10)
        self._ensure_mavros_subscribers(force=True)

        # Periodic timers
        self._topic_scan_timer = rospy.Timer(
            rospy.Duration(max(0.5, self.topic_scan_interval)),
            self._scan_mavros_topics,
        )
        self._publish_timer = rospy.Timer(
            rospy.Duration(max(0.05, 1.0 / max(0.1, self.rate_limit))),
            self._publish_state,
        )

        if self.gcs_ip:
            rospy.loginfo(
                "AeroView bridge started: drone_id=%s, unicast=%s:%s, odom=%s",
                self.drone_id,
                self.gcs_ip,
                self.port,
                self.odom_topic,
            )
        else:
            rospy.loginfo(
                "AeroView bridge started: drone_id=%s, broadcast=%s:%s, odom=%s",
                self.drone_id,
                self.broadcast_ip,
                self.port,
                self.odom_topic,
            )

    @staticmethod
    def _dedup(items: List[str]) -> List[str]:
        out: List[str] = []
        seen = set()
        for item in items:
            if not item or item in seen:
                continue
            seen.add(item)
            out.append(item)
        return out

    def _normalize_mavros_namespace(self) -> str:
        namespace = str(self.mavros_namespace or "").strip()
        if not namespace:
            return "/mavros"
        if not namespace.startswith("/"):
            namespace = "/" + namespace
        while "//" in namespace:
            namespace = namespace.replace("//", "/")
        if namespace.endswith("/"):
            namespace = namespace[:-1]
        return namespace

    def _topic_score(self, topic: str, explicit_topic: str, suffix: str) -> int:
        score = 0
        default_topic = "{}/{}".format(self._normalize_mavros_namespace(), suffix)

        if explicit_topic and topic == explicit_topic:
            score += 1000
        if topic == default_topic:
            score += 900
        if topic == "/mavros/{}".format(suffix):
            score += 850
        if topic.endswith("/mavros/{}".format(suffix)):
            score += 600

        hints = [
            "/drone_{}/".format(self.drone_id),
            "/drone{}/".format(self.drone_id),
            "/uav_{}/".format(self.drone_id),
            "/uav{}/".format(self.drone_id),
            "/iris_{}/".format(self.drone_id),
            "/iris{}/".format(self.drone_id),
        ]
        if any(hint in topic for hint in hints):
            score += 300
        elif "/mavros/" in topic:
            score += 100

        return score

    def _topic_candidates(self, explicit_topic: str, suffix: str) -> List[str]:
        candidates: List[str] = []
        if explicit_topic:
            candidates.append(explicit_topic)

        ns_default = "{}/{}".format(self._normalize_mavros_namespace(), suffix)
        exact = "/mavros/{}".format(suffix)
        namespaced = [
            "/drone_{}/mavros/{}".format(self.drone_id, suffix),
            "/drone{}/mavros/{}".format(self.drone_id, suffix),
            "/uav{}/mavros/{}".format(self.drone_id, suffix),
            "/uav_{}/mavros/{}".format(self.drone_id, suffix),
            "/iris_{}/mavros/{}".format(self.drone_id, suffix),
            "/iris{}/mavros/{}".format(self.drone_id, suffix),
            ns_default,
            exact,
        ]
        for topic in namespaced:
            candidates.append(topic)
        return self._dedup(candidates)

    def _select_topic(
        self,
        available_topics: List[str],
        explicit_topic: str,
        suffix: str,
    ) -> str:
        candidates = self._topic_candidates(explicit_topic, suffix)
        available = set(available_topics)
        suffix_match = "/mavros/{}".format(suffix)
        matching = [topic for topic in available_topics if topic.endswith(suffix_match)]

        scored_published = []
        for topic in self._dedup(candidates + matching):
            if topic not in available:
                continue
            scored_published.append((self._topic_score(topic, explicit_topic, suffix), topic))

        if scored_published:
            scored_published.sort(reverse=True)
            return scored_published[0][1]

        # If nothing is currently published, subscribe to the best default candidate.
        return candidates[0]

    def _ensure_mavros_subscribers(self, force: bool = False):
        try:
            published = [topic for topic, _msg_type in rospy.get_published_topics()]
        except rospy.ROSException:
            published = []

        specs: Dict[str, Tuple[str, str, object, object]] = {
            "state": (self.mavros_state_topic, "state", State, self.state_callback),
            "extended_state": (
                self.mavros_extended_state_topic,
                "extended_state",
                ExtendedState,
                self.extended_state_callback,
            ),
            "battery": (self.mavros_battery_topic, "battery", BatteryState, self.battery_callback),
            "statustext": (
                self.mavros_statustext_topic,
                "statustext/recv",
                StatusText,
                self.statustext_callback,
            ),
        }

        for key, (explicit, suffix, msg_type, callback) in specs.items():
            target_topic = self._select_topic(published, explicit, suffix)
            current_topic = self._mavros_topics.get(key)
            if (not force) and current_topic == target_topic:
                continue

            old_sub = self._mavros_subscribers.get(key)
            if old_sub is not None:
                old_sub.unregister()

            self._mavros_subscribers[key] = rospy.Subscriber(
                target_topic, msg_type, callback, queue_size=10
            )
            self._mavros_topics[key] = target_topic
            rospy.loginfo("AeroView bridge: %s topic -> %s", key, target_topic)

    def _scan_mavros_topics(self, _event):
        self._ensure_mavros_subscribers(force=False)

    def state_callback(self, msg):
        self.armed = msg.armed
        self.mode = msg.mode
        self.connected = msg.connected
        self._state_updated_at = time.time()
        self._state_cb_count += 1

        # MAV_STATE: 6=EMERGENCY, 8=FLIGHT_TERMINATION
        if hasattr(msg, "system_status"):
            self.kill_switch = msg.system_status in (6, 8)

    def extended_state_callback(self, msg):
        # landed_state: 0=undefined, 1=on_ground, 2=in_air, 3=takeoff, 4=landing
        self.landed_state = msg.landed_state if hasattr(msg, "landed_state") else 0

    def battery_callback(self, msg):
        self.battery_voltage = round(msg.voltage, 2)
        if msg.percentage >= 0:
            self.battery_percent = max(0, min(100, int(msg.percentage * 100)))
            self._battery_valid = True
        else:
            # Some systems report -1 for unknown percentage. Estimate from 4S voltage.
            self.battery_percent = max(0, min(100, int((msg.voltage - 14.0) / 2.8 * 100)))
            self._battery_valid = msg.voltage > 0.0
        self._battery_updated_at = time.time()
        self._battery_cb_count += 1

    def statustext_callback(self, msg):
        # Severity: 0=EMERGENCY ... 4=WARNING, 5=NOTICE, 6=INFO, 7=DEBUG
        if msg.severity <= 4:
            self.errors.append(
                {
                    "time": int(time.time()),
                    "severity": msg.severity,
                    "text": msg.text,
                }
            )

    def odom_callback(self, msg):
        self.position = {
            "x": round(msg.pose.pose.position.x, 3),
            "y": round(msg.pose.pose.position.y, 3),
            "z": round(msg.pose.pose.position.z, 3),
        }
        self.velocity = {
            "x": round(msg.twist.twist.linear.x, 3),
            "y": round(msg.twist.twist.linear.y, 3),
            "z": round(msg.twist.twist.linear.z, 3),
        }
        self.orientation = {
            "x": round(msg.pose.pose.orientation.x, 4),
            "y": round(msg.pose.pose.orientation.y, 4),
            "z": round(msg.pose.pose.orientation.z, 4),
            "w": round(msg.pose.pose.orientation.w, 4),
        }

    def _age_ms(self, updated_at: float) -> int:
        if updated_at <= 0.0:
            return -1
        return int(max(0.0, time.time() - updated_at) * 1000.0)

    def _warn_if_callbacks_stale(self, mode_age_ms: int, battery_age_ms: int):
        warn_age_ms = int(max(1.0, self.callback_warn_age_sec) * 1000.0)
        if mode_age_ms < 0 or mode_age_ms > warn_age_ms:
            rospy.logwarn_throttle(
                5.0,
                "AeroView bridge: stale MAVROS state callback age=%sms topic=%s",
                mode_age_ms,
                self._mavros_topics.get("state", "unknown"),
            )
        if battery_age_ms < 0 or battery_age_ms > warn_age_ms:
            rospy.logwarn_throttle(
                5.0,
                "AeroView bridge: stale MAVROS battery callback age=%sms topic=%s",
                battery_age_ms,
                self._mavros_topics.get("battery", "unknown"),
            )

    def _publish_state(self, _event):
        now = time.time()
        mode_age_ms = self._age_ms(self._state_updated_at)
        battery_age_ms = self._age_ms(self._battery_updated_at)

        mode_valid = (
            self._state_updated_at > 0.0
            and mode_age_ms >= 0
            and mode_age_ms <= int(self.mavros_valid_window * 1000.0)
            and bool(self.mode)
            and self.mode != "UNKNOWN"
        )
        battery_valid = (
            self._battery_valid
            and self._battery_updated_at > 0.0
            and battery_age_ms >= 0
            and battery_age_ms <= int(self.mavros_valid_window * 1000.0)
        )

        self._warn_if_callbacks_stale(mode_age_ms, battery_age_ms)

        state = {
            "telemetry_version": 2,
            "sent_at_ms": int(now * 1000.0),
            "drone_id": self.drone_id,
            "position": self.position,
            "velocity": self.velocity,
            "orientation": self.orientation,
            "armed": self.armed,
            "mode": self.mode,
            "connected": self.connected,
            "battery_percent": self.battery_percent,
            "battery_voltage": self.battery_voltage,
            "kill_switch": self.kill_switch,
            "errors": list(self.errors),
            "mode_valid": mode_valid,
            "mode_age_ms": mode_age_ms,
            "battery_valid": battery_valid,
            "battery_age_ms": battery_age_ms,
            "state_topic": self._mavros_topics.get("state", ""),
            "battery_topic": self._mavros_topics.get("battery", ""),
            "state_cb_count": self._state_cb_count,
            "battery_cb_count": self._battery_cb_count,
            "state_cb_age_ms": mode_age_ms,
            "battery_cb_age_ms": battery_age_ms,
        }

        try:
            # Use unicast to GCS if gcs_ip is set, otherwise broadcast
            target_ip = self.gcs_ip if self.gcs_ip else self.broadcast_ip
            self.sock.sendto(json.dumps(state).encode(), (target_ip, self.port))
        except Exception as e:
            rospy.logwarn_throttle(5.0, "AeroView send failed: %s", e)


if __name__ == "__main__":
    rospy.init_node("aeroview_bridge")
    bridge = AeroViewBridge()
    rospy.spin()

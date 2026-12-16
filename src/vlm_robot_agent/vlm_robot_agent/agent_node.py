import base64
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Dict, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from openai import OpenAI
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
import yaml


DEFAULT_LOCATIONS: Dict[str, Tuple[float, float, float]] = {
    "起点": (-1.8, -0.5, 0.0),
    "A区": (0.5, 0.5, 0.0),
    "B区": (-0.5, 1.5, 1.57),
    "C区": (1.5, -0.5, 3.14),
}


def load_dotenv_if_present() -> None:
    """零额外依赖的轻量 .env 加载器（优先保留终端已 export 的环境变量）。"""
    candidates = [Path.cwd() / ".env"]
    for parent in Path(__file__).resolve().parents:
        candidates.append(parent / ".env")

    for env_path in candidates:
        if env_path.is_file():
            for raw_line in env_path.read_text(encoding="utf-8").splitlines():
                line = raw_line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, value = line.split("=", 1)
                key = key.strip()
                value = value.strip().strip('"').strip("'")
                if key and key not in os.environ:
                    os.environ[key] = value
            break


def load_locations(yaml_path: str) -> Dict[str, Tuple[float, float, float]]:
    if not yaml_path or not os.path.isfile(yaml_path):
        return dict(DEFAULT_LOCATIONS)

    with open(yaml_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    raw_locs = data.get("locations", {})
    parsed: Dict[str, Tuple[float, float, float]] = {}
    for name, cfg in raw_locs.items():
        parsed[str(name)] = (
            float(cfg["x"]),
            float(cfg["y"]),
            float(cfg.get("yaw", 0.0)),
        )
    return parsed or dict(DEFAULT_LOCATIONS)


class SensorAndMotionNode(Node):
    """运行在后台独立线程：负责订阅相机/定位以及发布底盘旋转指令。"""

    def __init__(self):
        super().__init__("vlm_sensor_motion_node")

        default_yaml = ""
        try:
            share_dir = get_package_share_directory("vlm_robot_agent")
            default_yaml = os.path.join(share_dir, "config", "locations.yaml")
        except Exception:
            pass

        self.declare_parameter("camera_topic", "/camera/image_raw")
        self.declare_parameter("pose_topic", "/amcl_pose")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("locations_file", default_yaml)

        camera_topic = self.get_parameter("camera_topic").get_parameter_value().string_value
        pose_topic = self.get_parameter("pose_topic").get_parameter_value().string_value
        cmd_vel_topic = self.get_parameter("cmd_vel_topic").get_parameter_value().string_value
        self.locations_file = (
            self.get_parameter("locations_file").get_parameter_value().string_value
        )

        self.bridge = CvBridge()
        self._lock = threading.Lock()
        self._latest_img_msg: Optional[Image] = None
        self._latest_pose: Optional[Tuple[float, float, float]] = None

        self.create_subscription(Image, camera_topic, self._img_cb, 10)
        amcl_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, pose_topic, self._pose_cb, amcl_qos
        )
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.get_logger().info(
            f"传感器节点已启动 | camera={camera_topic} | pose={pose_topic} | cmd_vel={cmd_vel_topic}"
        )

    def _img_cb(self, msg: Image) -> None:
        # 仅保存最新帧引用，按需调用时再解码，避免高频 1080p 图像占满 CPU
        with self._lock:
            self._latest_img_msg = msg

    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        with self._lock:
            self._latest_pose = (round(p.x, 2), round(p.y, 2), round(math.degrees(yaw), 1))

    def get_image_base64(self) -> Optional[str]:
        with self._lock:
            msg = self._latest_img_msg
        if msg is None:
            return None

        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"图像转换失败: {e}")
            return None

        h, w = img.shape[:2]
        if w > 640:
            scale = 640.0 / w
            img = cv2.resize(img, (640, int(h * scale)))

        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            return None
        return base64.b64encode(buf.tobytes()).decode("utf-8")

    def get_pose(self) -> Optional[Tuple[float, float, float]]:
        with self._lock:
            return self._latest_pose

    def rotate_degrees(self, degrees: float, angular_speed: float = 0.6) -> None:
        rad = math.radians(degrees)
        duration = abs(rad) / angular_speed
        twist = Twist()
        twist.angular.z = angular_speed if rad >= 0 else -angular_speed

        end_time = time.time() + duration
        while time.time() < end_time and rclpy.ok():
            self.cmd_pub.publish(twist)
            time.sleep(0.1)

        self.cmd_pub.publish(Twist())
        time.sleep(0.3)


class VLMRobotAgent:
    def __init__(
        self,
        sensor_node: SensorAndMotionNode,
        navigator: BasicNavigator,
        locations: Dict[str, Tuple[float, float, float]],
    ):
        self.sensor = sensor_node
        self.nav = navigator
        self.locations = locations

        api_key = os.environ.get("OPENAI_API_KEY", "").strip()
        base_url = os.environ.get(
            "OPENAI_BASE_URL", "https://open.bigmodel.cn/api/paas/v4/"
        ).strip()
        self.vlm_model = os.environ.get("VLM_MODEL", "glm-5.3-flash").strip()
        self.llm_model = os.environ.get("LLM_MODEL", self.vlm_model).strip()
        self.reasoning_effort = os.environ.get("REASONING_EFFORT", "").strip()

        if not api_key:
            raise RuntimeError(
                "未检测到 OPENAI_API_KEY！请在 .env 文件中填写或通过 export OPENAI_API_KEY=... 设置。"
            )

        self.client = OpenAI(api_key=api_key, base_url=base_url)
        print(
            f"🧠 已连接模型 | planner={self.llm_model} | vision={self.vlm_model}"
            + (f" | reasoning_effort={self.reasoning_effort}" if self.reasoning_effort else "")
        )
        loc_names = list(self.locations.keys())

        self.messages = [
            {
                "role": "system",
                "content": (
                    "你是一个运行在 ROS 2 移动机器人上的具身智能助手。"
                    f"地图上已知的地点有：{loc_names}。"
                    "请根据用户指令合理调用工具：导航去目标点、原地旋转调整视角、通过摄像头观察环境。"
                    "完成任务后用简洁清晰的中文向用户汇报结果。"
                ),
            }
        ]

        self.tools = [
            {
                "type": "function",
                "function": {
                    "name": "navigate_to",
                    "description": f"导航前往地图上指定的语义地点。可选地点：{loc_names}",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "location": {
                                "type": "string",
                                "enum": loc_names,
                                "description": "目标地点名称",
                            }
                        },
                        "required": ["location"],
                    },
                },
            },
            {
                "type": "function",
                "function": {
                    "name": "rotate_in_place",
                    "description": "让机器人原地旋转一定角度，用于环顾四周或寻找物体。正数向左转，负数向右转。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "degrees": {
                                "type": "number",
                                "description": "旋转角度，例如 90、-90、180",
                            }
                        },
                        "required": ["degrees"],
                    },
                },
            },
            {
                "type": "function",
                "function": {
                    "name": "look_at_camera",
                    "description": "获取机器人当前摄像头实时画面，并让视觉模型回答你关于画面的问题。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "question": {
                                "type": "string",
                                "description": "你想通过摄像头确认什么，例如'前方有什么物体或障碍物？'",
                            }
                        },
                        "required": ["question"],
                    },
                },
            },
            {
                "type": "function",
                "function": {
                    "name": "get_current_pose",
                    "description": "查询机器人当前在地图中的坐标 (x, y) 和朝向角度。",
                    "parameters": {"type": "object", "properties": {}},
                },
            },
        ]

    # ---------- 底层工具实现 ----------
    def _tool_navigate_to(self, location: str) -> str:
        if location not in self.locations:
            return f"失败：未知地点 {location}，可用地点为 {list(self.locations.keys())}"

        x, y, yaw = self.locations[location]
        goal = PoseStamped()
        goal.header.frame_id = "map"
        # 零时间戳表示使用最新 TF，同时兼容仿真时间 (use_sim_time) 与真实小车
        goal.header.stamp.sec = 0
        goal.header.stamp.nanosec = 0
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        print(f"🚗 [Nav2] 正在前往【{location}】({x}, {y}) ...")
        self.nav.goToPose(goal)
        while not self.nav.isTaskComplete():
            time.sleep(0.3)

        result = self.nav.getResult()
        if result == TaskResult.SUCCEEDED:
            return f"已成功到达【{location}】。"
        if result == TaskResult.CANCELED:
            return f"前往【{location}】的任务被取消。"
        return f"前往【{location}】失败（可能被障碍物堵住或目标不可达）。"

    def _tool_rotate_in_place(self, degrees: float) -> str:
        print(f"🔄 [底盘] 原地旋转 {degrees} 度 ...")
        self.sensor.rotate_degrees(float(degrees))
        return f"已完成原地旋转 {degrees} 度。"

    def _tool_look_at_camera(self, question: str) -> str:
        print(f"👀 [视觉] 正在拍照并分析：{question}")
        img_b64 = self.sensor.get_image_base64()
        if not img_b64:
            return "无法获取摄像头画面（请检查摄像头话题是否正常发布）。"

        req_kwargs = {
            "model": self.vlm_model,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": f"你是机器人的眼睛，请客观简洁地回答：{question}",
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:image/jpeg;base64,{img_b64}"},
                        },
                    ],
                }
            ],
        }
        if self.reasoning_effort:
            req_kwargs["reasoning_effort"] = self.reasoning_effort

        try:
            resp = self.client.chat.completions.create(**req_kwargs)
            answer = resp.choices[0].message.content or "未获取到描述。"
        except Exception as e:
            answer = f"视觉模型调用失败：{e}"
        print(f"🖼️ [视觉结果] {answer}")
        return answer

    def _tool_get_current_pose(self) -> str:
        pose = self.sensor.get_pose()
        if pose is None:
            return "暂未收到定位位姿（请确认已在 RViz2 中完成 2D Pose Estimate 初始化）。"
        return f"当前位置：x={pose[0]}m, y={pose[1]}m, 朝向={pose[2]}度。"

    def _dispatch_tool(self, name: str, args: dict) -> str:
        if name == "navigate_to":
            return self._tool_navigate_to(args["location"])
        if name == "rotate_in_place":
            return self._tool_rotate_in_place(args["degrees"])
        if name == "look_at_camera":
            return self._tool_look_at_camera(args["question"])
        if name == "get_current_pose":
            return self._tool_get_current_pose()
        return f"未知工具：{name}"

    # ---------- Agent 主循环 ----------
    def chat(self, user_text: str) -> None:
        self.messages.append({"role": "user", "content": user_text})
        for _ in range(16):
            req_kwargs = {
                "model": self.llm_model,
                "messages": self.messages,
                "tools": self.tools,
            }
            if self.reasoning_effort:
                req_kwargs["reasoning_effort"] = self.reasoning_effort

            try:
                resp = self.client.chat.completions.create(**req_kwargs)
            except Exception as e:
                print(f"\n❌ 模型调用失败：{e}\n")
                return

            msg = resp.choices[0].message
            assistant_entry = msg.model_dump(exclude_none=True)
            # GLM-5 系列在多轮 tool_calls 中需要保留 reasoning_content 以维持思考连贯性
            reasoning_content = getattr(msg, "reasoning_content", None)
            if reasoning_content:
                assistant_entry["reasoning_content"] = reasoning_content
            self.messages.append(assistant_entry)

            if not msg.tool_calls:
                print(f"\n🤖 机器人回复：{msg.content}\n")
                return

            for tc in msg.tool_calls:
                try:
                    args = json.loads(tc.function.arguments or "{}")
                except json.JSONDecodeError:
                    args = {}
                result = self._dispatch_tool(tc.function.name, args)
                self.messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": tc.id,
                        "content": str(result),
                    }
                )

        # 达到最大步数后强制让模型做一次总结汇报，而不是直接截断
        try:
            self.messages.append(
                {
                    "role": "user",
                    "content": "请停止调用工具，直接总结你刚才完成的操作和看到的所有内容。",
                }
            )
            resp = self.client.chat.completions.create(
                model=self.llm_model, messages=self.messages
            )
            print(f"\n🤖 机器人回复：{resp.choices[0].message.content}\n")
        except Exception as e:
            print(f"\n🤖 已达到单轮最大工具调用步数上限（总结失败：{e}）。\n")


def main() -> None:
    load_dotenv_if_present()
    rclpy.init()

    # 1. 传感器与底盘节点放到后台线程 spin
    sensor_node = SensorAndMotionNode()
    locations = load_locations(sensor_node.locations_file)
    print(f"🗺️ 已加载语义地点：{list(locations.keys())}")

    executor = SingleThreadedExecutor()
    executor.add_node(sensor_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # 2. Nav2 控制器留在主线程（避免 BasicNavigator 内部 spin 冲突）
    navigator = BasicNavigator()
    print("⏳ 正在等待 Nav2 导航服务就绪...")
    # 直接轮询 navigate_to_pose Action Server，避免 Humble 下 waitUntilNav2Active()
    # 因 FastDDS 丢一次 /amcl/get_state 响应而永久卡死
    while rclpy.ok() and not navigator.nav_to_pose_client.wait_for_server(timeout_sec=2.0):
        print("⏳ 仍在等待 /navigate_to_pose 服务上线（请确认 Nav2 已启动）...")
    print("✅ Nav2 已就绪！你可以开始用自然语言指挥小车了（输入 exit 退出）。\n")

    agent = VLMRobotAgent(sensor_node, navigator, locations)

    try:
        while rclpy.ok():
            user_input = input("🧑 你的指令 > ").strip()
            if not user_input:
                continue
            if user_input.lower() in ("exit", "quit", "q"):
                break
            agent.chat(user_input)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        sensor_node.destroy_node()
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

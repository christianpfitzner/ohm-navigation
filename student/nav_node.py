#!/usr/bin/env python3
"""The navigation node of the lab (given). It calls your code in rrt.py, follow.py and car.py.

    ros2 launch ohm_navigation navigation.launch.py                              # terminal 1
    ros2 run ohm_navigation nav_node.py --ros-args -p task:=1                    # terminal 2

    task 1                plan with the RRT, the robot stands; with path:=car the car RRT
    task 2, path:=point   drive straight to the parameter `point` or to a point set with RViz "2D Goal Pose"
    task 2, path:=sine    follow a test path with the carrot; also square and eight
    task 2, path:=rrt     plan, shorten the path and follow it
    task 2, path:=car     plan with the car RRT and follow the arcs

    ros2 param set /nav step 1.0                                                 # plans again with the new value

The robot is a car when the simulator says so on /sim/robots (launch argument car:=true). The car drives at v_max
and turns no tighter than its steering allows.

Subscribes /map, /<robot>/truth, /<robot>/scan (its 20 Hz are the clock of the controller), /sim/robots and
/goal_pose (RViz "2D Goal Pose").
Publishes /<robot>/cmd_vel and, for RViz and the monitor, /<robot>/nav/{tree, path, inflated, markers, info}.
"""
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
for path in (HERE, os.path.dirname(HERE)):                     # student/ and the package
    if path not in sys.path:
        sys.path.insert(0, path)

import numpy as np                                            # noqa: E402
import rclpy                                                  # noqa: E402
from geometry_msgs.msg import Point, PoseStamped, Twist, Vector3   # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path                  # noqa: E402
from rcl_interfaces.msg import ParameterDescriptor            # noqa: E402
from rclpy.executors import ExternalShutdownException         # noqa: E402
from rclpy.node import Node                                   # noqa: E402
from rclpy.parameter import Parameter                         # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile            # noqa: E402
from sensor_msgs.msg import LaserScan                         # noqa: E402
from std_msgs.msg import ColorRGBA, String                    # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray        # noqa: E402

import car                                                    # noqa: E402
import follow                                                 # noqa: E402
import rrt                                                    # noqa: E402
from ohm_navigation import grid as gridmod, season            # noqa: E402
from ohm_navigation.navigator import PARAMETERS as NAV, PATHS, STEER_MAX, WHEELBASE, Navigator   # noqa: E402

PARAMETERS = dict({
    "robot": "muster",
    "task": 1,                  # 1 plan, 2 drive
    "goal": [19.75, 13.75],     # m, goal of the RRT
    "point": [6.5, 11.5],       # m, target of task 2 with path:=point
    "animate": 4.0,             # s to show the tree growing; 0 = at once
    "xmas": "auto",             # auto | true | false
}, **NAV)
NEW_PLAN = set(NAV) | {"goal", "point"}                        # a change of these starts a new plan
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ANY = ParameterDescriptor(dynamic_typing=True)                 # accepts -p step:=1 as well as 1.0


class NavNode(Node):

    def __init__(self):
        super().__init__("nav", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.p = {name: self.declare_parameter(name, value, ANY).value for name, value in PARAMETERS.items()}
        robot, self.task = self.p["robot"], int(self.p["task"])
        self.kind = "rrt" if self.task == 1 else str(self.p["path"]).lower()
        if self.kind not in PATHS:
            raise SystemExit(f"path:={self.kind}: use one of {', '.join(PATHS)}")
        self.xmas = season.festive(self.p["xmas"])
        self.pose, self.nav = None, None
        self.goal = tuple(float(v) for v in self.p["goal"])
        self.point = tuple(float(v) for v in self.p["point"])
        self.run = time.time()                                   # id of this run for the monitor
        self.vehicle = "mecanum"                                 # or "car", from /sim/robots
        self.growth = self.grown = None                          # animation of the RRT
        self.started, self.tick = None, 0
        self.changed = []                                        # parameters set at runtime, not yet applied
        self.cmd = self.create_publisher(Twist, f"/{robot}/cmd_vel", 10)
        self.pub_path = self.create_publisher(Path, f"/{robot}/nav/path", LATCHED)
        self.pub_inflated = self.create_publisher(OccupancyGrid, f"/{robot}/nav/inflated", LATCHED)
        self.pub_tree = self.create_publisher(MarkerArray, f"/{robot}/nav/tree", LATCHED)
        self.pub_markers = self.create_publisher(MarkerArray, f"/{robot}/nav/markers", 1)
        self.pub_info = self.create_publisher(String, f"/{robot}/nav/info", 10)
        self.create_subscription(PoseStamped, f"/{robot}/truth", self.on_pose, 10)
        self.create_subscription(LaserScan, f"/{robot}/scan", self.on_scan, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(String, "/sim/robots", self.on_robots, 10)
        self.create_timer(0.1, self.animate)
        self.add_post_set_parameters_callback(self.on_parameters)
        self.get_logger().info(f"task {self.task}: waiting for /map, /{robot}/truth and /{robot}/scan; "
                               f"{self.describe()}")
        if self.xmas:
            self.get_logger().info("Merry Christmas! Look at the tree in RViz.")

    def describe(self) -> str:
        p = self.p
        drive = f"v_max {p['v_max']} m/s, k_turn {p['k_turn']}"
        if self.kind == "point":
            return f"path point, drive to {self.point}, {drive}"
        if self.kind not in ("rrt", "car"):
            return f"path {self.kind}, lookahead {p['lookahead']} m, {drive}"
        seed = p["seed"] if int(p["seed"]) >= 0 else "random"
        text = (f"goal {self.goal}, radius {p['radius']} m, {'car RRT' if self.kind == 'car' else 'RRT'} step "
                f"{p['step']} m, goal_bias {p['goal_bias']}, iterations {p['iterations']}, seed {seed}")
        if self.kind == "car":
            text += f", steer_max {p['steer_max']} deg, heading_weight {p['heading_weight']}"
        if self.task == 2:
            text += f", lookahead {p['lookahead']} m" + (", Rudolph chases the carrot" if self.xmas else "")
        return text

    def params(self) -> dict:
        return {name: self.p[name] for name in NAV}

    def target(self):
        return self.point if self.kind == "point" else self.goal

    # ------------------------------------------------------------------ inputs

    def on_map(self, msg: OccupancyGrid) -> None:
        if self.nav is not None:
            return
        grid = gridmod.from_message(msg)
        self.nav = Navigator(self.task, grid, self.params(), rrt, follow, car)
        self.nav.vehicle = self.vehicle
        self.publish_inflated()
        self.get_logger().info(f"map {grid.shape[1]} x {grid.shape[0]} cells of {grid.resolution} m, inflated by "
                               f"{self.p['radius']} m")
        self.try_plan()

    def on_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self.pose = (msg.pose.position.x, msg.pose.position.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))
        if self.nav is not None and self.nav.state.plan is None:
            self.try_plan()

    def on_robots(self, msg: String) -> None:
        for robot in json.loads(msg.data):
            if robot.get("name") != self.p["robot"]:
                continue
            vehicle = "car" if str(robot.get("variant", "")).startswith("steering") else "mecanum"
            if vehicle != self.vehicle:
                self.vehicle = vehicle
                if self.nav is not None:
                    self.nav.vehicle = vehicle
                if vehicle == "car":
                    self.get_logger().info("the robot is a car: it drives at v_max and turns with a radius of at "
                                           f"least {WHEELBASE / math.tan(math.radians(STEER_MAX)):.2f} m")

    def on_goal(self, msg: PoseStamped) -> None:
        clicked = (round(msg.pose.position.x, 2), round(msg.pose.position.y, 2))
        if self.kind not in ("point", "rrt", "car"):
            self.get_logger().info(f"path {self.kind} does not use 2D Goal Pose")
            return
        if self.kind == "point":
            self.point = clicked
        else:
            self.goal = clicked
        self.get_logger().info(f"new {'point' if self.kind == 'point' else 'goal'} {clicked} from RViz")
        if self.nav is not None:
            self.try_plan()

    def on_parameters(self, parameters) -> None:
        for p in parameters:
            if p.name in self.p:
                self.p[p.name] = p.value                         # animate takes effect with the next plan
            if p.name in NEW_PLAN:
                self.changed.append(f"{p.name} {p.value}")

    def apply_parameters(self) -> None:
        """Called by the timer, so that `ros2 param set` returns before the planning starts."""
        self.get_logger().info("set " + ", ".join(self.changed))
        self.changed = []
        self.goal = tuple(float(v) for v in self.p["goal"])
        self.point = tuple(float(v) for v in self.p["point"])
        if self.nav is None:
            return
        try:
            nav = Navigator(self.task, self.nav.grid, self.params(), rrt, follow, car)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        nav.vehicle = self.vehicle
        self.nav, self.kind = nav, nav.kind
        self.publish_inflated()
        self.try_plan()

    def try_plan(self) -> None:
        if self.nav is None or self.pose is None:
            return
        if self.task == 2:
            self.run = time.time()                               # the monitor starts a new run
        plan = self.nav.set_goal(self.pose, self.target())
        self.log_events()
        self.show_plan(plan)

    def on_scan(self, msg: LaserScan) -> None:
        """One step of the controller with the latest pose."""
        if self.nav is None or self.pose is None:
            return
        t, pose = stamp(msg), self.pose
        plan_before = self.nav.state.plan
        v, omega = self.nav.control(t, pose)
        self.cmd.publish(Twist(linear=Vector3(x=float(v)), angular=Vector3(z=float(omega))))
        if self.nav.state.plan is not plan_before:
            self.show_plan(self.nav.state.plan)
        self.log_events()
        self.publish_markers(pose)
        s = self.nav.state
        goal = s.plan.goal if s.plan is not None and self.kind in ("point", "rrt", "car") else None
        info = {"run": self.run, "t": t, "task": self.task, "path": self.kind, "vehicle": self.vehicle, "goal": goal,
                "reached": s.reached, "v": v, "omega": omega, "xmas": self.xmas}
        if s.plan is not None:
            info.update({"length": s.plan.short, "nodes": s.plan.nodes, "ms": s.plan.ms, "found": s.plan.found})
        self.pub_info.publish(String(data=json.dumps(info)))

    def log_events(self) -> None:
        for line in self.nav.state.events:
            self.get_logger().info(line)
        self.nav.state.events.clear()

    # ------------------------------------------------------------------ RViz: animation of the tree

    def show_plan(self, plan) -> None:
        """RRT: the edges in the order they were added, then the path. Other paths at once."""
        self.publish_path(None)
        self.started = None
        if plan.tree is not None:
            self.growth = plan
        else:
            self.growth = self.grown = None
            self.pub_tree.publish(MarkerArray(markers=[delete_all()]))
            self.publish_path(plan)
        self.animate()

    def share(self) -> float:
        """Share of the animation shown so far, 0 to 1."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.started is None:
            self.started = now
        span = float(self.p["animate"])
        return 1.0 if span <= 0 else min(1.0, (now - self.started) / span)

    def animate(self) -> None:
        self.tick += 1
        if self.changed:
            self.apply_parameters()
        if self.growth is not None:
            plan, share = self.growth, self.share()
            self.publish_tree(plan, int(round(share * (len(plan.tree.nodes) - 1))))
            if share >= 1.0:
                self.publish_path(plan)
                self.growth, self.grown = None, plan
        elif self.grown is not None and self.xmas and self.tick % 5 == 0:
            self.publish_tree(self.grown, len(self.grown.tree.nodes) - 1)       # lights blink

    def publish_tree(self, plan, k: int) -> None:
        """The first k edges of the tree, blue (first) to red (last); then the RRT path in amber. An edge of the
        car RRT is an arc, drawn with every second pose."""
        nodes, parent = plan.tree.nodes[:, :2], plan.tree.parent
        arcs = getattr(plan.tree, "edges", None)
        now = self.get_clock().now().to_msg()
        edges = marker(0, "tree", Marker.LINE_LIST, now, (1.0, 1.0, 1.0, 1.0), (0.025, 0.0, 0.0))
        dots = marker(1, "nodes", Marker.POINTS, now, (1.0, 1.0, 1.0, 1.0), (0.06, 0.06, 0.0))
        colours = season.branch_colours(k) if self.xmas else blue_to_red(k)
        for i in range(1, k + 1):
            points = [nodes[parent[i]]] + ([q[:2] for q in arcs[i][::-2][::-1]] if arcs else [nodes[i]])
            r, g, bl = (float(c) for c in colours[i - 1])
            rgba = ColorRGBA(r=r, g=g, b=bl, a=0.9)
            for a, b in zip(points, points[1:]):
                edges.points += [Point(x=float(a[0]), y=float(a[1]), z=0.03),
                                 Point(x=float(b[0]), y=float(b[1]), z=0.03)]
                edges.colors += [rgba, rgba]
            dots.points.append(Point(x=float(nodes[i][0]), y=float(nodes[i][1]), z=0.03))
            dots.colors.append(rgba)
        out = [delete_all(), edges, dots]
        grown = k >= len(nodes) - 1
        if grown and plan.raw and plan.path is not plan.raw:
            raw = marker(2, "rrt path", Marker.LINE_STRIP, now, (1.0, 0.75, 0.1, 0.9), (0.04, 0.0, 0.0))
            raw.points = [Point(x=float(x), y=float(y), z=0.04) for x, y in plan.raw]
            out.append(raw)
        if self.xmas:
            out += self.decorations(nodes[:k + 1], now, grown)
        self.pub_tree.publish(MarkerArray(markers=out))

    def decorations(self, nodes, now, grown) -> list:
        out = []
        points, colours = season.baubles(nodes)
        if len(points):
            balls = marker(10, "baubles", Marker.SPHERE_LIST, now, (1.0, 1.0, 1.0, 1.0), (0.2, 0.2, 0.2))
            balls.points = [Point(x=float(x), y=float(y), z=0.12) for x, y in points]
            balls.colors = [ColorRGBA(r=float(r), g=float(g), b=float(b), a=1.0) for r, g, b in colours]
            out.append(balls)
        if grown:
            points, rgba = season.lights(nodes, self.tick // 5)
            if len(points):
                bulbs = marker(11, "lights", Marker.POINTS, now, (1.0, 1.0, 1.0, 1.0), (0.1, 0.1, 0.0))
                bulbs.points = [Point(x=float(x), y=float(y), z=0.15) for x, y in points]
                bulbs.colors = [ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(c[3])) for c in rgba]
                out.append(bulbs)
        top = marker(12, "star", Marker.TRIANGLE_LIST, now, season.GOLD + (1.0,), (1.0, 1.0, 1.0))
        top.points = [Point(x=x, y=y, z=0.2) for x, y in season.star(tuple(map(float, nodes[0])))]
        out.append(top)
        return out

    # ------------------------------------------------------------------ RViz: maps, path, markers

    def grid_message(self, values) -> OccupancyGrid:
        g = self.nav.grid
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = g.resolution
        msg.info.height, msg.info.width = g.shape
        msg.info.origin.position.x, msg.info.origin.position.y = g.x0, g.y0
        msg.info.origin.orientation.w = 1.0
        msg.data = gridmod.to_message_data(values)
        return msg

    def publish_inflated(self) -> None:
        """99 (cyan): not allowed for the robot centre; 100 (purple): walls."""
        values = np.where(self.nav.inflated, 99, 0)
        values[self.nav.grid.occupied] = 100
        self.pub_inflated.publish(self.grid_message(values))

    def publish_path(self, plan) -> None:
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in (plan.path if plan is not None else []):
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.pub_path.publish(msg)

    def publish_markers(self, pose) -> None:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()
        s = self.nav.state
        markers.markers.append(delete_all())
        goal = self.target() if self.kind in ("point", "rrt", "car") else None
        if goal is not None and self.xmas:
            box = marker(0, "goal", Marker.CUBE, now, (0.8, 0.1, 0.1, 1.0), (0.45, 0.45, 0.35))
            band = marker(3, "ribbon", Marker.CUBE, now, season.GOLD + (1.0,), (0.5, 0.09, 0.37))
            cross = marker(4, "ribbon", Marker.CUBE, now, season.GOLD + (1.0,), (0.09, 0.5, 0.37))
            for m in (box, band, cross):
                m.pose.position.x, m.pose.position.y, m.pose.position.z = goal[0], goal[1], 0.18
            markers.markers += [box, band, cross]
        elif goal is not None:
            cylinder = marker(0, "goal", Marker.CYLINDER, now, (0.1, 0.8, 0.3, 0.8), (0.3, 0.3, 0.1))
            cylinder.pose.position.x, cylinder.pose.position.y = goal
            markers.markers.append(cylinder)
        if self.xmas and self.task == 2:
            nose = marker(5, "nose", Marker.SPHERE, now, (1.0, 0.05, 0.05, 1.0), (0.13, 0.13, 0.13))
            nose.pose.position.x, nose.pose.position.y = season.nose(pose)
            nose.pose.position.z = 0.15
            markers.markers.append(nose)
        if self.xmas and s.reached:
            x, y = s.plan.goal
            text = marker(6, "ho", Marker.TEXT_VIEW_FACING, now, (1.0, 1.0, 1.0, 1.0), (0.0, 0.0, 0.5))
            text.text = "Ho ho ho!"
            text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y + 0.8, 0.5
            markers.markers.append(text)
        if self.task == 2 and self.kind != "point" and s.plan is not None and s.plan.found and not s.reached:
            cx, cy = s.plan.dense[s.carrot]
            carrot = marker(1, "carrot", Marker.SPHERE, now, (1.0, 0.45, 0.0, 1.0), (0.15, 0.15, 0.15))
            carrot.pose.position.x, carrot.pose.position.y = float(cx), float(cy)
            markers.markers.append(carrot)
        self.pub_markers.publish(markers)


def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def marker(ident, ns, kind, stamp, rgba, scale) -> Marker:
    m = Marker()
    m.header.frame_id, m.header.stamp = "map", stamp
    m.ns, m.id, m.type, m.action = ns, ident, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m


def delete_all() -> Marker:
    m = Marker()
    m.header.frame_id, m.action = "map", Marker.DELETEALL
    return m


def blue_to_red(n: int) -> np.ndarray:
    """n x 3 colours from blue to red."""
    share = np.linspace(0.0, 1.0, max(n, 1))[:n, None]
    return (1 - share) * np.array([0.2, 0.45, 1.0]) + share * np.array([1.0, 0.25, 0.2])


def main() -> None:
    rclpy.init()
    node = NavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # shut down while a callback was publishing: nothing to report
    finally:
        try:
            node.cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

"""Вузол місії: зліт, перемикання контрольних точок, посадка."""
import json
import time

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from ..core.geometry import absolute_targets
from ..core.mission import MissionState as S
from ..core.mission import WaypointTracker
from ..core.routes import load_route
from . import common

GUIDED, LAND = 4, 9
AIRBORNE = (S.TAKING_OFF, S.HOVERING, S.NAVIGATING, S.HOLDING)


class MissionNode(Node):

    def __init__(self):
        super().__init__("mission_manager")
        p = common.declare(
            self, route_file="", route_id="R09", tolerance=0.20, settle_time=1.5,
            altitude=1.5, hover_time=3.0, hold_time=1.0, ekf_settle=20.0,
            system_timeout=300.0, prearm_timeout=200.0, takeoff_timeout=40.0,
            leg_timeout=240.0, mission_timeout=900.0, landing_timeout=90.0)
        self.params = p
        self.deltas, self.adjusted = load_route(p["route_file"], p["route_id"])
        self.finished = False
        self.success = False
        self.state = None
        self.entered_at = 0.0
        self.flight_started = None
        self.waypoints = None
        self.position = self.altitude = self.ground = None
        self.status = None
        self.safety_ready = False
        self.obstacles_ready = False
        self.busy = False
        self.retry_at = 0.0
        self.abort_reason = None

        self.state_pub = self.create_publisher(String, "mission/state", common.LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, "mission/goal", common.LATCHED)
        self.event_pub = self.create_publisher(String, "mission/events", common.EVENTS)
        self.create_subscription(Status, "ap/v1/status", self.on_status, 10)
        self.create_subscription(Odometry, "odometry", self.on_odometry, 10)
        self.create_subscription(String, "safety/status", self.on_safety, common.LATCHED)
        self.create_subscription(String, "planner/events", self.on_planner, common.EVENTS)
        self.create_subscription(String, "obstacles/events", self.on_obstacles, common.EVENTS)
        self.prearm = self.create_client(Trigger, "ap/v1/prearm_check")
        self.mode = self.create_client(ModeSwitch, "ap/v1/mode_switch")
        self.arm = self.create_client(ArmMotors, "ap/v1/arm_motors")
        self.takeoff = self.create_client(Takeoff, "ap/v1/experimental/takeoff")
        self.handlers = {
            S.WAITING_FOR_SYSTEM: self.wait_system, S.PREARM_CHECK: self.check_prearm,
            S.SETTING_GUIDED: self.set_guided, S.ARMING: self.do_arm,
            S.TAKING_OFF: self.take_off, S.HOVERING: self.hover,
            S.NAVIGATING: self.navigate, S.HOLDING: self.hold, S.LANDING: self.land,
            S.WAITING_FOR_LANDING: self.wait_landing}
        self.enter(S.WAITING_FOR_SYSTEM)
        self.create_timer(0.1, self.step)

    # --- вхідні дані -------------------------------------------------------
    def on_status(self, message):
        self.status = message

    def on_odometry(self, message):
        p = message.pose.pose.position
        self.position, self.altitude = (p.x, p.y), p.z
        if self.waypoints is None:
            self.ground = p.z
            targets = absolute_targets(self.position, self.deltas)
            self.waypoints = WaypointTracker(targets, self.params["tolerance"],
                                             self.params["settle_time"])
            self.event("route", start=self.position, targets=targets, adjusted=self.adjusted)

    def on_safety(self, message):
        data = json.loads(message.data)
        if data["event"] == "ready":
            self.safety_ready = True
        elif data["event"] == "abort":
            self.abort(data["reason"])

    def on_planner(self, message):
        if json.loads(message.data)["event"] == "plan_failed":
            self.abort("route cannot be built")

    def on_obstacles(self, message):
        if json.loads(message.data)["event"] == "static_ready":
            self.obstacles_ready = True

    # --- автомат станів ----------------------------------------------------
    @property
    def elapsed(self) -> float:
        return common.seconds(self) - self.entered_at

    def enter(self, state):
        self.state = state
        self.entered_at = common.seconds(self)
        self.state_pub.publish(String(data=state.name))
        self.event("state", state=state.name)
        self.get_logger().info(f"state: {state.name}")

    def step(self):
        if self.flight_started is not None and self.state in AIRBORNE:
            if not self.status.armed and self.elapsed > 2.0:
                self.fail("vehicle disarmed unexpectedly")
                return
            if common.seconds(self) - self.flight_started > self.params["mission_timeout"]:
                self.abort("mission timeout")
        handler = self.handlers.get(self.state)
        if handler is not None:
            handler()

    def wait_system(self):
        if self.entered_at == 0.0:  # перші тики: /clock ще не надійшов
            self.entered_at = common.seconds(self)
            return
        clients = (self.prearm, self.mode, self.arm, self.takeoff)
        if (all(c.service_is_ready() for c in clients) and self.safety_ready
                and self.obstacles_ready and self.waypoints is not None
                and self.status is not None):
            self.enter(S.PREARM_CHECK)
        elif self.elapsed > self.params["system_timeout"]:
            self.fail("system components are not available")

    def check_prearm(self):
        if self.elapsed > self.params["prearm_timeout"]:
            self.fail("pre-arm check was not passed in time")
        elif self.elapsed > self.params["ekf_settle"]:
            self.request(self.prearm, Trigger.Request(), lambda r: r.success,
                         S.SETTING_GUIDED, "pre-arm check", retry=True)

    def set_guided(self):
        self.request(self.mode, ModeSwitch.Request(mode=GUIDED),
                     lambda r: r.status and r.curr_mode == GUIDED, S.ARMING, "GUIDED mode")

    def do_arm(self):
        self.request(self.arm, ArmMotors.Request(arm=True), lambda r: r.result,
                     S.TAKING_OFF, "arming", retry=True)

    def take_off(self):
        if self.flight_started is None:
            self.flight_started = common.seconds(self)
            self.event("takeoff_started")
            self.request(self.takeoff, Takeoff.Request(alt=float(self.params["altitude"])),
                         lambda r: r.status, None, "takeoff")
        elif self.altitude - self.ground > 0.9 * self.params["altitude"]:
            self.enter(S.HOVERING)
        elif self.elapsed > self.params["takeoff_timeout"]:
            self.abort("takeoff timeout")

    def hover(self):
        if self.elapsed > self.params["hover_time"]:
            self.start_leg()

    def start_leg(self):
        self.goal_pub.publish(common.pose_stamped(self, self.waypoints.current))
        self.enter(S.NAVIGATING)

    def navigate(self):
        if self.waypoints.update(self.position, common.seconds(self)):
            number, error = self.waypoints.index, self.waypoints.errors[-1]
            self.event("waypoint", number=number, error=error, actual=self.position,
                       target=self.waypoints.targets[number - 1])
            self.get_logger().info(f"waypoint {number} reached, error {error:.3f} m")
            self.enter(S.HOLDING)
        elif self.elapsed > self.params["leg_timeout"]:
            self.abort("leg timeout")

    def hold(self):
        if self.elapsed < self.params["hold_time"]:
            return
        if self.waypoints.done:
            self.success = True
            self.enter(S.LANDING)
        else:
            self.start_leg()

    def land(self):
        self.request(self.mode, ModeSwitch.Request(mode=LAND),
                     lambda r: r.status and r.curr_mode == LAND, S.WAITING_FOR_LANDING,
                     "LAND mode", retry=True)

    def wait_landing(self):
        if not self.status.flying:
            self.finish(S.FINISHED if self.abort_reason is None else S.ERROR)
        elif self.elapsed > self.params["landing_timeout"]:
            self.fail("landing timeout")

    # --- службові дії ------------------------------------------------------
    def request(self, client, message, accepted, next_state, name, retry=False):
        """Асинхронний виклик сервісу ArduPilot з обробкою відмови."""
        if self.busy or common.seconds(self) < self.retry_at:
            return
        self.busy = True
        asked_in = self.state

        def done(future):
            self.busy = False
            if self.state != asked_in:
                return
            try:
                success = accepted(future.result())
            except Exception as error:  # відмова транспорту або сервісу
                success = False
                self.get_logger().error(f"{name}: {error}")
            if success:
                self.get_logger().info(f"{name}: accepted")
                if next_state is not None:
                    self.enter(next_state)
            elif retry and self.elapsed < self.params["prearm_timeout"]:
                self.get_logger().warning(f"{name}: rejected, retry")
                self.retry_at = common.seconds(self) + 2.0
            else:
                self.fail(f"{name} rejected")

        client.call_async(message).add_done_callback(done)

    def abort(self, reason):
        """Безпечне завершення: посадка в поточному місці."""
        if self.state not in AIRBORNE:
            return
        self.abort_reason = reason
        self.get_logger().error(f"mission aborted: {reason}")
        self.event("abort", reason=reason)
        self.enter(S.LANDING)

    def fail(self, reason):
        self.abort_reason = reason
        self.get_logger().error(reason)
        self.event("abort", reason=reason)
        self.finish(S.ERROR)

    def finish(self, state):
        self.enter(state)
        self.event("finished", success=self.success and state == S.FINISHED,
                   reason=self.abort_reason, position=self.position)
        self.finished = True

    def event(self, event, **data):
        self.event_pub.publish(common.json_message(event=event, t=common.seconds(self), **data))

    def on_exit(self):
        time.sleep(1.0)  # підписники мають отримати останні повідомлення


def main(args=None):
    common.run(MissionNode, args)

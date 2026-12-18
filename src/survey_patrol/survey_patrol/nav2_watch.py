"""Watches a robot's Nav2 bringup and finishes it when Nav2's lifecycle manager gave up.

Why: on a busy computer one Nav2 server can miss another for its 10 s wait. Then the lifecycle
manager stops the whole bringup ("Failed to bring up all requested nodes. Aborting bringup."),
and Nav2 rejects every goal for the rest of the run (seen in run 20261207_111409: the rover's
bt_navigator did not find compute_path_to_pose). The manager's own RESET does not help: it
stops at the first node that is not active (nav2_lifecycle_manager reset(), not hard).

So, after the manager had its time (grace_s), this node asks each Nav2 server for its lifecycle
state (its standard get_state service) and moves the ones that are not active on, in the
manager's order: unconfigured -> configure -> activate; inactive -> activate. At most
`attempts` times, `retry_s` apart. When all are active it says so once and publishes
nav2/active (std_msgs/Bool, latched): the dispatcher waits for it.

  in   <ns>/<server>/get_state      lifecycle_msgs/GetState
  out  <ns>/<server>/change_state   lifecycle_msgs/ChangeState
       nav2/active                  std_msgs/Bool, latched: true once every server is active

The decision (repair_steps) has no ROS in it: tests/test_dispatch.py.
"""

import time

from survey_patrol.nav2_container import NODE_NAMES

UNCONFIGURED, INACTIVE, ACTIVE = 1, 2, 3          # lifecycle_msgs/State ids
CONFIGURE, ACTIVATE = 1, 3                        # lifecycle_msgs/Transition ids
SERVERS = tuple(NODE_NAMES)                       # the four servers and the collision monitor


def repair_steps(states):
    """[(server, transition)] that bring every server to active, in the manager's order.
    states: {server: state id, or None when it did not answer}. A server that did not answer,
    or is in another state (finalized, in a transition), is left alone."""
    steps = []
    for server, state in states.items():
        if state == UNCONFIGURED:
            steps += [(server, CONFIGURE), (server, ACTIVATE)]
        elif state == INACTIVE:
            steps.append((server, ACTIVATE))
    return steps


def main(args=None):
    import rclpy
    from lifecycle_msgs.srv import ChangeState, GetState
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool

    names = {ACTIVATE: "activate", CONFIGURE: "configure"}
    labels = {UNCONFIGURED: "unconfigured", INACTIVE: "inactive", ACTIVE: "active", None: "silent"}

    class Nav2Watch(Node):
        def __init__(self):
            super().__init__("nav2_watch")
            p = self.declare_parameter
            self.grace_s = float(p("grace_s", 90.0).value)
            self.retry_s = float(p("retry_s", 20.0).value)
            self.attempts = int(p("attempts", 3).value)
            self.servers = list(p("servers", list(SERVERS)).value)
            self.active_pub = self.create_publisher(
                Bool, "nav2/active",
                QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
            self.get = {s: self.create_client(GetState, f"{s}/get_state") for s in self.servers}
            self.change = {s: self.create_client(ChangeState, f"{s}/change_state")
                           for s in self.servers}

        def call(self, client, request, timeout_s=10.0):
            if not client.wait_for_service(timeout_sec=timeout_s):
                return None
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_s)
            return future.result() if future.done() else None

        def states(self):
            out = {}
            for server in self.servers:
                reply = self.call(self.get[server], GetState.Request(), 5.0)
                out[server] = None if reply is None else reply.current_state.id
            return out

        def say(self, text):
            self.get_logger().info(text)

        def run(self):
            start = time.monotonic()
            # The manager's own bringup first: wait for all active, or for the grace time
            while rclpy.ok():
                states = self.states()
                if all(s == ACTIVE for s in states.values()):
                    return self.done()
                if time.monotonic() - start >= self.grace_s:
                    break
                rclpy.spin_once(self, timeout_sec=5.0)
            for attempt in range(1, self.attempts + 1):
                text = ", ".join(f"{k} {labels.get(v, v)}" for k, v in states.items())
                self.say(f"Nav2 is not active after its bringup ({text}): finishing it "
                         f"(attempt {attempt} of {self.attempts})")
                for server, transition in repair_steps(states):
                    request = ChangeState.Request()
                    request.transition.id = transition
                    reply = self.call(self.change[server], request, 30.0)
                    ok = reply is not None and reply.success
                    self.say(f"  {names[transition]} {server}: {'ok' if ok else 'FAILED'}")
                    if not ok:
                        break
                end = time.monotonic() + self.retry_s
                while rclpy.ok() and time.monotonic() < end:
                    rclpy.spin_once(self, timeout_sec=1.0)
                states = self.states()
                if all(s == ACTIVE for s in states.values()):
                    return self.done()
            self.get_logger().error(
                f"Nav2 is still not active after {self.attempts} attempts: goals will be "
                "rejected. Look at the lines above this one (which server failed and why).")
            return 1

        def done(self):
            self.say("Nav2 is active: " + ", ".join(self.servers))
            self.active_pub.publish(Bool(data=True))
            while rclpy.ok():                 # stay: the latched message stays available
                rclpy.spin_once(self, timeout_sec=1.0)
            return 0

    rclpy.init(args=args)
    node = Nav2Watch()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

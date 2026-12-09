import heapq
import itertools
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose, Spin


class Point:
    def __init__(self, x, y, theta):
        self.x = x
        self.y = y
        self.theta = theta
        self.links = []

    def createLinks(self, points):
        for p in points:
            if p is not self:
                self.links.append((p, ManhattanDistance(self, p)))

    def connect(self, other):
        cost = ManhattanDistance(self, other)
        self.links.append((other, cost))
        other.links.append((self, cost))


def ManhattanDistance(p1, p2):
    return abs(p1.x - p2.x) + abs(p1.y - p2.y)


def Astar(start, goal):
    counter = itertools.count()  # tie-breaker so the heap never compares Points
    open_heap = [(ManhattanDistance(start, goal), next(counter), start)]
    came_from = {}
    g_score = {start: 0.0}
    closed = set()

    while open_heap:
        _, _, current = heapq.heappop(open_heap)

        if current is goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1]

        if current in closed:
            continue
        closed.add(current)

        for neighbor, cost in current.links:
            tentative_g = g_score[current] + cost
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + ManhattanDistance(neighbor, goal)
                heapq.heappush(open_heap, (f, next(counter), neighbor))

    return None  # no path found


def best_tour(start, stops, return_to_start=False):
    """Find the cheapest order to visit every stop (brute-force TSP using A* legs)."""
    leg_cache = {}

    def leg(a, b):
        if (a, b) not in leg_cache:
            path = Astar(a, b)
            if path is None:
                leg_cache[(a, b)] = (None, math.inf)
            else:
                cost = sum(ManhattanDistance(p, q)
                           for p, q in zip(path, path[1:]))
                leg_cache[(a, b)] = (path, cost)
        return leg_cache[(a, b)]

    best_seq, best_cost = None, math.inf

    for order in itertools.permutations(stops):
        seq = [start, *order]
        if return_to_start:
            seq.append(start)

        total = 0
        for a, b in zip(seq, seq[1:]):
            total += leg(a, b)[1]
            if total >= best_cost:  # prune
                break
        else:
            best_seq, best_cost = seq, total

    if best_seq is None:
        return None, math.inf

    full_path = [start]
    for a, b in zip(best_seq, best_seq[1:]):
        full_path.extend(leg(a, b)[0][1:])

    return full_path, best_cost


class RobotNode(Node):
    def __init__(self):
        super().__init__('robot_path_node')

        # AMCL publishes with transient-local QoS, so match it
        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, qos)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_client = ActionClient(self, Spin, 'spin')

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.got_pose = False

    def amcl_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x = p.x
        self.y = p.y
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))
        self.got_pose = True

    def send_and_wait(self, client, goal_msg):
        """Send a goal and block until it finishes. Returns True on success."""
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Action server not available')
            return False

        send_future = client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Goal rejected')
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        status = result_future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(f'Goal finished with status {status}')
            return False
        return True

    def navigate_to(self, x, y, theta):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        #goal.pose.pose.orientation.z = math.sin(theta / 2.0)
        #goal.pose.pose.orientation.w = math.cos(theta / 2.0)
        return self.send_and_wait(self.nav_client, goal)

    def rotate_to(self, target_yaw):
        """Spin in place until the robot faces target_yaw (radians, map frame)."""
        # Let the latest AMCL pose arrive before computing the turn
        rclpy.spin_once(self, timeout_sec=0.2)

        # Shortest signed turn in -pi..pi (Spin's target_yaw is relative)
        delta = math.atan2(math.sin(target_yaw - self.yaw),
                           math.cos(target_yaw - self.yaw))
        if abs(delta) < 0.05:
            return True  # already facing the right way

        goal = Spin.Goal()
        goal.target_yaw = float(delta)
        # The default time_allowance is 0, which can make the spin time out
        # immediately, so set an explicit limit.
        goal.time_allowance.sec = 20
        return self.send_and_wait(self.spin_client, goal)


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()

    # Wait for the first pose in the map frame
    while rclpy.ok() and not node.got_pose:
        rclpy.spin_once(node)

    startPos = Point(node.x, node.y, node.yaw)

    southWall = Point(4.0, 14.0, -2.299)
    corridor = Point(-6.25, 9.7, -0.257)
    entrance = Point(0.25, 1.25, 1.758)
    center = Point(2, 8.5, 2.766)
    cove = Point(0, 9.9, -1.073)

    stops = [southWall, corridor, entrance, center, cove]
    points = [startPos, *stops]

    for p in points:
        p.createLinks(points)

    full_path, cost = best_tour(startPos, stops, return_to_start=False)

    if full_path is None:
        print("No route visits every point")
    else:
        print(f"Total Cost: {cost}")

        prev = full_path[0]  # startPos
        for p in full_path[1:]:
            # 1. Turn to face the next point
            heading = math.atan2(p.y - prev.y, p.x - prev.x)
            if not node.rotate_to(heading):
                print("Rotation failed, stopping")
                break

            # 2. Drive there and finish at that point's chosen theta
            if not node.navigate_to(p.x, p.y, p.theta):
                print(f"Failed to reach ({p.x}, {p.y}), stopping")
                break

            prev = p
            
            time.sleep(5)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

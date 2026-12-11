"""Coupled DEVS model for the RMFS example."""

from math import inf

from socs.devs import CollisionCheckingCoupledDEVS, DEVSph

from .MRobot import MRobot
from .PSensor import PSensor


class RMFS(CollisionCheckingCoupledDEVS):
    def __init__(self, name="RMFS", *, collision_check=False):
        super().__init__(name, collision_check=collision_check)
        self.aabbs = {}

    def set_init_total_state(self, t):
        super().set_init_total_state(t)
        self.aabbs = {}

    def Delta_y(self, t):
        # A reserved extension must be delivered by the controller's zero-time
        # Command before a simultaneous old-target arrival/turn is executed.
        # Other ties follow names, never object identity or set iteration order.
        if self.IMM:
            controller = getattr(self, 'controller', None)

            def priority(model):
                if hasattr(model, 'traffic_manager') and model.phase == 'Command':
                    return 0, model.name
                # Collect availability reports at this time before dispatch.
                if model is controller and getattr(model, 'dispatch_pending', False):
                    return 2, model.name
                return 1, model.name

            selected = min(self.IMM, key=priority)
            self.IMM = {selected}
        return super().Delta_y(t)

    def collision_pairs(self, t):
        """Refresh fixed rack footprints and sweep along X to find contact pairs."""
        robots = {model.name: model for model in self.M if isinstance(model, MRobot)}
        self.aabbs = {}
        for name, robot in robots.items():
            x, y = robot.position_at(t)
            half_x, half_y = (side/2 for side in robot.rack_size)
            self.aabbs[name] = ((x-half_x,y-half_y), (x+half_x,y+half_y))
        boxes = sorted(self.aabbs.items(), key=lambda item: item[1][0][0])
        for index, (name, (lower,upper)) in enumerate(boxes):
            for other, (other_lower,other_upper) in boxes[index+1:]:
                if other_lower[0] > upper[0]:
                    break
                if lower[1] <= other_upper[1] and other_lower[1] <= upper[1]:
                    yield robots[name], robots[other]

    def collision_targets(self, robot):
        yield robot
        yield from (sensor for sensor, _ in self.Z.get((robot, "!motion_plan"), ()) if isinstance(sensor, PSensor))

    def notify_collision(self, target, partners, t):
        if not partners:
            return target.delta_x(None)
        if target.phase == "Collided":
            return False
        return super().notify_collision(target, partners, t)

    def on_new_contact(self, pair, t):
        print(f"Collision {pair} at={t}")

    def set_snapshot(self, snapshot):
        super().set_snapshot(snapshot)
        self.aabbs = {}


class Controller(DEVSph):
    def __init__(self, robot_count, order_count):
        super().__init__("Controller", variables={"pending_orders": []})
        self.order_count = order_count
        self.add_input_ports("?report", "?orders")
        for number in range(1, robot_count + 1):
            self.add_output_ports(f"!command_{number}", f"!grant_{number}")
        self.add_phase("Idle", tau=inf, initial=True)
        self.add_external_transition("Idle", "Idle", input_port="?orders",
                                     reschedule=False, action=Controller.receive_orders)

    def receive_orders(self, event):
        self._variable["pending_orders"].extend(event.value)


class Robot(DEVSph):
    def __init__(self, number):
        super().__init__(f"Robot{number}")
        self.number = number
        self.add_input_ports("?command", "?grant")
        self.add_output_ports("!report")
        self.add_phase("Idle", tau=inf, initial=True)

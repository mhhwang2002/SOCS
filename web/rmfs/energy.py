"""Incremental battery energy estimate for the web playback clock."""

from bisect import bisect_right
from functools import lru_cache
from json import loads

from examples.RMFS.MotionEnergyCollector import attach_motion_collector
from examples.RMFS.Tests.run_crossing_energy_comparison import DEFAULT_CONFIG, traction_work


@lru_cache(maxsize=1)
def energy_config():
    return loads(DEFAULT_CONFIG.read_text(encoding='utf-8-sig'))


class FleetEnergy:
    def __init__(self, model, *, rack_mass=None, robot_mass=None):
        config = energy_config()
        rack_mass = config['rack_mass_kg'] if rack_mass is None else rack_mass
        robot_mass = config['robot_mass_kg'] if robot_mass is None else robot_mass
        self.collector = attach_motion_collector(model, model.robots, track_load=True)
        self.names = tuple(robot.name for robot in model.robots)
        self.event_index = dict.fromkeys(self.names, 0)
        self.completed_work = 0.
        self.masses = (robot_mass, robot_mass + rack_mass)
        self.rolling = config['rolling_coefficient'] * config['gravity_m_s2']
        self.efficiency = config['drive_efficiency']
        self.auxiliary_power = len(self.names) * config['auxiliary_power_w']

    def work(self, name, event, end):
        start, origin, profile = event
        if profile is None or end <= start:
            return 0.
        load = self.collector._variable.load[name]
        loaded = load[bisect_right(load, start, key=lambda entry: entry[0]) - 1][1]
        mass = self.masses[loaded]
        return (traction_work(profile, mass, self.rolling, min(end - origin, profile.duration))
                - traction_work(profile, mass, self.rolling, start - origin))

    def watt_hours(self, time):
        active_work = 0.
        for name in self.names:
            events = self.collector._variable.events[name]
            index = self.event_index[name]
            while index + 1 < len(events):
                self.completed_work += self.work(name, events[index], events[index + 1][0])
                index += 1
            self.event_index[name] = index
            if events:
                active_work += self.work(name, events[index], time)
        traction = (self.completed_work + active_work) / self.efficiency
        return (traction + self.auxiliary_power * time) / 3600

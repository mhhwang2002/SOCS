"""Coupled DEVS with optional post-input collision detection and notification."""

from .CoupledDEVS import CoupledDEVS
from .TESBase import PortValue


class CollisionCheckingCoupledDEVS(CoupledDEVS):
    """Subclasses supply collision pairs; this model routes the resulting events."""

    def __init__(self, name, parent=None, tl=0, tn=float("inf"), *, collision_check=False):
        super().__init__(name, parent, tl, tn)
        self.collision_check = collision_check
        self.active_contacts = set()
        self.collision_history = []

    def set_init_total_state(self, t):
        super().set_init_total_state(t)
        self.active_contacts.clear()
        self.collision_history.clear()

    def Delta_x(self, x, t):
        rescheduled = super().Delta_x(x, t)
        if self.collision_check:
            return self.check_collision(t) or bool(rescheduled)
        return rescheduled

    def collision_pairs(self, t):
        """Yield pairs of distinct descendant model objects in contact at time t."""
        raise NotImplementedError("Override collision_pairs(t) with a geometry check")

    def descendants(self):
        pending = list(reversed(self.M))
        while pending:
            child = pending.pop()
            yield child
            if isinstance(child, CoupledDEVS):
                pending.extend(reversed(child.M))

    def contact_name(self, model):
        return model.path.removeprefix(f"{self.path}.")

    def collision_targets(self, model):
        """A subclass may also notify observers coupled to the affected model."""
        yield model

    def notify_collision(self, target, partners, t):
        if partners and "?collided" in target.IP:
            return target.Delta_x(PortValue("?collided", partners), t)
        return False

    def on_new_contact(self, pair, t):
        """Optional notification for the start of a contact episode."""

    def check_collision(self, t):
        pairs = tuple(self.collision_pairs(t))
        if not pairs and not self.active_contacts:
            return False
        models = {self.contact_name(model): model for model in self.descendants()}
        contacts = set()
        for a, b in pairs:
            first, second = self.contact_name(a), self.contact_name(b)
            if a is b or models.get(first) is not a or models.get(second) is not b:
                raise ValueError("Collision pairs must contain two distinct descendant models")
            contacts.add(tuple(sorted((first, second))))
        previous = self.active_contacts
        self.active_contacts = contacts
        for pair in sorted(contacts - previous):
            self.collision_history.append((t, pair))
            self.on_new_contact(pair, t)

        affected = {name for pair in previous | contacts for name in pair}
        rescheduled = False
        for name in sorted(affected & models.keys()):
            partners = tuple(sorted(b if a == name else a for a, b in contacts if name in (a, b)))
            for target in self.collision_targets(models[name]):
                before = target.tNext
                changed = bool(self.notify_collision(target, partners, t)) or target.tNext != before
                if changed:
                    target.parent.update_tn(update_parent=True)
                    rescheduled = True
        return rescheduled

    def get_snapshot(self):
        return {"active_contacts": tuple(sorted(self.active_contacts)),
                "collision_history": tuple(self.collision_history)}

    def set_snapshot(self, snapshot):
        self.active_contacts = set(snapshot["active_contacts"])
        self.collision_history = list(snapshot["collision_history"])

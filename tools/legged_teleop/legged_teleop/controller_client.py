"""Poll controller_manager without blocking input or velocity publication."""

from controller_manager_msgs.srv import ListControllers, SwitchController

from .keyboard import switch_plan


class Controllers:
    def __init__(self, node):
        self.motion = node.keys.motion
        self.listing = node.create_client(ListControllers, 'controller_manager/list_controllers')
        self.switch = node.create_client(SwitchController, 'controller_manager/switch_controller')
        self.states = {}
        self.updated = -float('inf')
        self.next_poll = 0.0
        self.pending = None
        self.switching = False
        self.message = ''

    def fresh(self, now):
        return not self.switching and now - self.updated < 1.0

    def refresh(self):
        """Require a new list request, without disturbing an in-flight switch."""
        if not self.switching and self.pending is not None:
            self.listing.remove_pending_request(self.pending)
            self.pending = None
        self.next_poll = 0.0

    def request(self, target, now):
        if not self.fresh(now):
            return
        if not self.switch.service_is_ready():
            self.message = 'Switch service unavailable'
            return
        try:
            start, stop = switch_plan(self.states, target, self.motion)
        except ValueError as error:
            self.message = str(error)
            return
        if not start and not stop:
            self.message = 'Already in requested mode'
            return
        # An earlier list reply must never confirm a new switch.
        self.refresh()
        req = SwitchController.Request()
        req.activate_controllers = start
        req.deactivate_controllers = stop
        req.strictness = req.STRICT
        req.activate_asap = True
        req.timeout.sec = 2
        self.updated = -float('inf')
        self.switching = True
        self.message = 'Switching to ' + (target or 'no motion controller')
        self.pending = self.switch.call_async(req)
        self.deadline = now + 3.0

    def poll(self, now):
        if self.pending is not None:
            if self.pending.done():
                error = self.pending.exception()
                if error:
                    self.message = str(error)
                elif self.switching:
                    self.message = '' if self.pending.result().ok else 'Switch rejected'
                else:
                    reply = self.pending.result()
                    self.states = {c.name: c.state for c in reply.controller}
                    self.updated = now
                    if self.message == 'List timed out':
                        self.message = ''
            elif now >= self.deadline:
                client = self.switch if self.switching else self.listing
                client.remove_pending_request(self.pending)
                self.message = 'Switch timed out' if self.switching else 'List timed out'
            else:
                return
            self.pending = None
            if self.switching:
                self.next_poll = now
            self.switching = False
        if now >= self.next_poll and self.listing.service_is_ready():
            self.pending = self.listing.call_async(ListControllers.Request())
            self.deadline = now + 0.8
            self.next_poll = now + 0.25

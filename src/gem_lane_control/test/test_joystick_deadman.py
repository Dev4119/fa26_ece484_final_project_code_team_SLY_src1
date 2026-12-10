from gem_lane_control.joystick_deadman import JoystickDeadman


class _FakeEvent:
    def pump(self):
        pass


class _FakePygame:
    event = _FakeEvent()


class _FakeJoystick:
    def __init__(self):
        self.buttons = {}

    def get_button(self, button):
        return self.buttons.get(button, 0)


def _deadman(latch):
    joystick = _FakeJoystick()
    deadman = object.__new__(JoystickDeadman)
    deadman.require_deadman = True
    deadman.latch = latch
    deadman.button_indices = (6,)
    deadman.available = True
    deadman._pygame = _FakePygame()
    deadman._joystick = joystick
    deadman._latched_active = False
    deadman._was_pressed = False
    deadman.error = ''
    return deadman, joystick


def test_hold_deadman_requires_button_pressed():
    deadman, joystick = _deadman(latch=False)

    assert not deadman.active()
    joystick.buttons[6] = 1
    assert deadman.active()
    joystick.buttons[6] = 0
    assert not deadman.active()


def test_latched_deadman_toggles_on_button_rising_edge():
    deadman, joystick = _deadman(latch=True)

    assert not deadman.active()
    joystick.buttons[6] = 1
    assert deadman.active()
    assert deadman.active()
    joystick.buttons[6] = 0
    assert deadman.active()
    joystick.buttons[6] = 1
    assert not deadman.active()

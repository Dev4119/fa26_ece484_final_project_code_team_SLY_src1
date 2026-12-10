from __future__ import annotations

from collections.abc import Iterable


class JoystickDeadman:
    """Reads the GEM joystick deadman without crashing when joystick support is absent."""

    def __init__(
        self,
        require_deadman: bool = True,
        button_indices: Iterable[int] | None = None,
        latch: bool = False,
    ):
        self.require_deadman = require_deadman
        self.latch = latch
        configured_buttons = (6, 7) if button_indices is None else button_indices
        self.button_indices = tuple(int(button) for button in configured_buttons)
        self.available = False
        self._pygame = None
        self._joystick = None
        self._latched_active = False
        self._was_pressed = False
        self.error = ''
        if not require_deadman:
            return
        if not self.button_indices:
            self.error = 'no joystick deadman buttons configured'
            return
        try:
            import pygame

            pygame.init()
            pygame.joystick.init()
            if pygame.joystick.get_count() == 0:
                self.error = 'no joystick connected'
                return
            self._pygame = pygame
            self._joystick = pygame.joystick.Joystick(0)
            self._joystick.init()
            self.available = True
        except Exception as exc:
            self.error = str(exc)

    def active(self) -> bool:
        if not self.require_deadman:
            return True
        if not self.available or self._pygame is None or self._joystick is None:
            return False
        try:
            self._pygame.event.pump()
            pressed = all(bool(self._joystick.get_button(button)) for button in self.button_indices)
            if not self.latch:
                return pressed
            if pressed and not self._was_pressed:
                self._latched_active = not self._latched_active
            self._was_pressed = pressed
            return self._latched_active
        except Exception as exc:
            self.error = str(exc)
            self.available = False
            return False

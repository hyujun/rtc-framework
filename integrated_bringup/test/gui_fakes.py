"""Fakes shared by the ``test_demo_gui_*.py`` files.

Only the ones that behave the same in two or more of those files live here; a
fake with its own surface or default stays next to the test that needs it.
"""

from __future__ import annotations

import types


def demo_gui():
    """Imported on use: app.py imports tkinter at module level."""
    from integrated_bringup.demo_gui.app import DemoControllerGUI

    return DemoControllerGUI


def bind(state, *names):
    """Bind the real ``DemoControllerGUI`` methods ``names`` to a duck-typed state."""
    for name in names:
        setattr(state, name, types.MethodType(getattr(demo_gui(), name), state))


def param_value(type_: int, string_value: str = "", double_array_value=()):
    """The ``ParameterValue`` fields a parameter readout looks at."""
    return types.SimpleNamespace(
        type=type_, string_value=string_value, double_array_value=list(double_array_value)
    )


class FakeVar:
    """A Tk variable."""

    def __init__(self, value=""):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class FakeLogger:
    """Records ``(level, message)`` for whatever level is called."""

    def __init__(self):
        self.lines = []

    def __getattr__(self, level):
        return lambda msg: self.lines.append((level, msg))


class DeferrableFuture:
    """A service future that runs its callback at once, unless ``defer_to`` is given.

    ``defer_to.pending`` then holds the callback: it models the response landing
    on the executor thread later, the only way to put a selection change between
    press and outcome.
    """

    def __init__(self, resp, raises: Exception | None, defer_to):
        self._resp = resp
        self._raises = raises
        self._defer_to = defer_to

    def result(self):
        if self._raises is not None:
            raise self._raises
        return self._resp

    def add_done_callback(self, cb):
        if self._defer_to is not None:
            self._defer_to.pending.append(lambda: cb(self))
        else:
            cb(self)

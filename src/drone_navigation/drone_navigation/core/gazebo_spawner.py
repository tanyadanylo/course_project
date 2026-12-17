"""Creating test obstacles in Gazebo through the `gz service` CLI."""

from __future__ import annotations

import subprocess
from typing import Callable, Sequence

Runner = Callable[[Sequence[str], float], str]


def box_sdf(name: str, x: float, y: float, size: float, height: float) -> str:
    """SDF of a static red box standing on the floor."""
    geometry = f'<geometry><box><size>{size} {size} {height}</size></box></geometry>'
    material = ('<material><ambient>0.8 0.1 0.1 1</ambient>'
                '<diffuse>0.9 0.1 0.1 1</diffuse></material>')
    return (
        f"<sdf version='1.9'><model name='{name}'><static>true</static>"
        f'<pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose>'
        f"<link name='body'><collision name='c'>{geometry}</collision>"
        f"<visual name='v'>{geometry}{material}</visual></link></model></sdf>"
    )


def _run(command: Sequence[str], timeout: float) -> str:
    return subprocess.check_output(list(command), timeout=timeout, text=True,
                                   stderr=subprocess.STDOUT)


class GazeboSpawner:
    """Calls /world/<name>/create with an EntityFactory request."""

    def __init__(self, world_name: str, runner: Runner = _run,
                 timeout: float = 10.0) -> None:
        """Store the world name and the command runner."""
        self.world_name = world_name
        self.runner = runner
        self.timeout = timeout

    def command(self, sdf: str) -> list[str]:
        """Build the gz CLI command."""
        escaped = sdf.replace('"', '\\"')
        return [
            'gz', 'service', '-s', f'/world/{self.world_name}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', str(int(self.timeout * 1000)),
            '--req', f'sdf: "{escaped}"',
        ]

    def spawn_box(self, name: str, x: float, y: float, size: float,
                  height: float) -> bool:
        """Create the box; True if Gazebo confirmed it."""
        try:
            reply = self.runner(self.command(box_sdf(name, x, y, size, height)),
                                self.timeout + 2.0)
        except (OSError, subprocess.SubprocessError):
            return False
        return 'data: true' in reply

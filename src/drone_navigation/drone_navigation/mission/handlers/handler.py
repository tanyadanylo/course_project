"""Base class of mission state handlers."""

from __future__ import annotations

from abc import ABC
from abc import abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..context import MissionContext


class StateHandler(ABC):
    """One handler per state; called every control period."""

    @abstractmethod
    def handle(self, ctx: 'MissionContext') -> None:
        """Perform the work of the state and decide on transitions."""

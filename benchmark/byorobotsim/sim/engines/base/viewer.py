"""Abstract interactive viewer adapter."""

from abc import ABC, abstractmethod
from typing import Any


class BaseViewer(ABC):
    @abstractmethod
    def launch(self, *args: Any) -> Any: ...

    @abstractmethod
    def sync(self, *args: Any) -> bool: ...

    @abstractmethod
    def close(self, viewer: Any) -> None: ...

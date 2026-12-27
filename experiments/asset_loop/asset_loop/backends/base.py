from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType


@dataclass
class Sample:
    generator: ModuleType
    root: Path
    backend: str
    row: dict
    render: bool
    parts: tuple = ()
    model: object = None

    @property
    def directory(self):
        return self.root / "models" / self.row["group"] / self.row["id"]

    def relative(self, path):
        return path.relative_to(self.root).as_posix()


class BackendAdapter(ABC):
    checks: tuple[str, ...]

    @abstractmethod
    def evaluate(self, sample: Sample) -> None:
        """Record the checks and artifacts for one sample."""

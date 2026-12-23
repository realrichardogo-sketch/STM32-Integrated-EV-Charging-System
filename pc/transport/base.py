"""Transport interface between the vehicle simulator and a CAN bus.

Implementations:
  sil.SilTransport          lockstep host SIL process (tests/sil/p3_sil) - SIMULATION
  virtual.VirtualBus        in-memory bus for pure-Python tests            - SIMULATION
  socketcan.SocketCanTransport  Linux SocketCAN (USB-CAN adapter)          - HARDWARE (not yet used)
A future STM32F103 UART-to-CAN bridge only needs another subclass (send / poll / now_ms / advance).
"""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field


@dataclass(frozen=True)
class Frame:
    """Classical CAN 2.0B frame with a 29-bit identifier."""
    can_id: int
    data: bytes
    t_ms: int = 0

    @property
    def dlc(self) -> int:
        return len(self.data)

    def __str__(self) -> str:
        return f"{self.t_ms:>8} {self.can_id:08X} {self.dlc} {self.data.hex(' ').upper()}"


@dataclass
class TransportInfo:
    kind: str                 # "sil", "virtual", "socketcan", ...
    is_hardware: bool         # True only for a physical bus
    detail: dict = field(default_factory=dict)


class Transport(ABC):
    info: TransportInfo

    @abstractmethod
    def send(self, frame: Frame) -> None:
        """Queue one frame for the bus (raises on failure)."""

    @abstractmethod
    def poll(self) -> list[Frame]:
        """Frames received since the last poll (charger -> vehicle)."""

    @abstractmethod
    def now_ms(self) -> int:
        """Current time of this transport's clock (virtual for SIL)."""

    @abstractmethod
    def advance(self, ms: int) -> None:
        """Let `ms` milliseconds pass (virtual step for SIL, sleep for hardware)."""

    def close(self) -> None:  # pragma: no cover - optional
        pass

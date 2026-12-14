"""The inventory address is one physical cassette on one original STEP tray."""
from dataclasses import dataclass, field


@dataclass
class Inventory:
    rows: list = field(default_factory=lambda: [[None] * 6 for _ in range(6)])

    @property
    def count(self):
        return sum(item is not None for tray in self.rows for item in tray)

    @property
    def full(self):
        return self.count == 36

    def next_slot(self):
        return next(((level, slot) for level, row in enumerate(self.rows)
                     for slot, item in enumerate(row) if item is None), None)

    def put(self, address, item):
        level, slot = address
        if self.rows[level][slot] is not None or any(item in row for row in self.rows):
            raise ValueError('occupied slot or duplicate product')
        self.rows[level][slot] = item

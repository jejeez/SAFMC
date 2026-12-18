"""Frontiers and the candidate spots to view them from."""
import numpy as np


def frontier_cells(occupied, seen, explored):
    """Unexplored, LiDAR-checked, free cells that touch an explored cell (4-neighbours)."""
    beside = np.zeros_like(explored)
    beside[1:] |= explored[:-1]
    beside[:-1] |= explored[1:]
    beside[:, 1:] |= explored[:, :-1]
    beside[:, :-1] |= explored[:, 1:]
    return seen & ~explored & ~occupied & beside


def candidate_cells(allowed, zone, spacing, max_candidates):
    """Flat indices of allowed cells inside `zone`, on a lattice `spacing` cells apart.

    If the lattice misses every allowed cell (a narrow pocket), all of them are used.
    """
    both = allowed & zone
    lattice = np.zeros_like(both)
    lattice[::spacing, ::spacing] = True
    cells = np.flatnonzero(both & lattice)
    if len(cells) == 0:
        cells = np.flatnonzero(both)
    if len(cells) > max_candidates:
        cells = cells[::int(np.ceil(len(cells) / max_candidates))]
    return cells

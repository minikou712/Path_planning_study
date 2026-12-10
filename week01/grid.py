"""Four-connected grid example for the first path-planning exercise."""

EXAMPLE_GRID = (
    "S.#..",
    ".#...",
    ".#.#G",
    ".....",
)
START = (0, 0)
GOAL = (2, 4)


def neighbors(
    grid: tuple[str, ...], point: tuple[int, int]
) -> list[tuple[int, int]]:
    """Return traversable cardinal neighbors in row-column coordinates."""
    row, col = point
    candidates = [(row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)]
    reachable = []
    for next_row, next_col in candidates:
        if 0 <= next_row < len(grid) and 0 <= next_col < len(grid[next_row]):
            if grid[next_row][next_col] != "#":
                reachable.append((next_row, next_col))
    return reachable

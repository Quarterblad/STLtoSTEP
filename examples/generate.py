"""Generate the STL inputs used by the repository examples."""

import math
import struct
from pathlib import Path


INPUTS = Path(__file__).resolve().parent / "inputs"


def write_stl(name, triangles):
    triangles = list(triangles)
    header = f"STL to STEP example: {name}".encode("ascii")
    with (INPUTS / f"{name}.stl").open("wb") as file:
        file.write(header.ljust(80, b" "))
        file.write(struct.pack("<I", len(triangles)))
        for a, b, c in triangles:
            file.write(struct.pack("<12fH", 0, 0, 0, *a, *b, *c, 0))


def stepped_cube(size=10, divisions=4):
    for axis in range(3):
        u, v = (axis + 1) % 3, (axis + 2) % 3
        for side in (0, 1):
            def at(x, y):
                position = [0, 0, 0]
                position[axis] = side * size
                position[u] = x * size / divisions
                position[v] = y * size / divisions
                return tuple(position)

            for i in range(divisions):
                for j in range(divisions):
                    a, b = at(i, j), at(i + 1, j)
                    c, d = at(i + 1, j + 1), at(i, j + 1)
                    if side:
                        yield a, b, c
                        yield a, c, d
                    else:
                        yield a, c, b
                        yield a, d, c


def loft_sections(sections):
    count = len(sections[0])
    for lower, upper in zip(sections, sections[1:]):
        for i in range(count):
            j = (i + 1) % count
            yield lower[i], lower[j], upper[j]
            yield lower[i], upper[j], upper[i]

    for ring, bottom in ((sections[0], True), (sections[-1], False)):
        center = tuple(sum(point[k] for point in ring) / count for k in range(3))
        for i in range(count):
            j = (i + 1) % count
            if bottom:
                yield center, ring[j], ring[i]
            else:
                yield center, ring[i], ring[j]


def revolve(profile, segments=72):
    angles = [i * math.tau / segments for i in range(segments)]
    sections = [
        [(radius * math.cos(angle), radius * math.sin(angle), z) for angle in angles]
        for z, radius in profile
    ]
    return loft_sections(sections)


def rounded_block():
    centers = ((7, 5), (3, 5), (3, 3), (7, 3))
    radius = 3
    segments = 10
    outline = []
    for corner, (x, y) in enumerate(centers):
        for i in range(segments + 1):
            angle = math.pi / 2 * (corner + i / segments)
            outline.append((x + radius * math.cos(angle), y + radius * math.sin(angle)))
    sections = [[(x, y, z) for x, y in outline] for z in (0, 10)]
    return loft_sections(sections)


def main():
    INPUTS.mkdir(parents=True, exist_ok=True)
    write_stl("subdivided-cube", stepped_cube())
    write_stl("rounded-block", rounded_block())
    write_stl("conical-chamfer", revolve([(0, 8), (3, 8), (4, 7), (9, 7)]))
    angles = [math.pi * (i - 12) / 36 for i in range(25)]
    write_stl("elliptical-fillet", revolve([(1.5 * math.sin(a), 6 + .6 * math.cos(a)) for a in angles]))


if __name__ == "__main__":
    main()

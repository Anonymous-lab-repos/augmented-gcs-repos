import numpy as np
from pydrake.geometry.optimization import (
    HPolyhedron,
    Point
)
from gcspy_precedence_specifications import augmented_gcs as ag
from gcspy_precedence_specifications import utils

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


def draw_room(region_specs, background, dx=0, dy=0):
    dx = dx*13
    dy = dy*8
    fig, ax = plt.subplots(figsize=(60, 60))
    bg = Rectangle((background[0][0]+dx,background[0][1]+dy),
                   background[1], background[2], facecolor='#484848', zorder=0)
    ax.add_patch(bg)

    for i, (bl, tr, label) in enumerate(region_specs):
        x1, y1 = bl
        x2, y2 = tr
        width = max(x2 - x1, 0.1)  # Minimum width so zero-size boxes show up
        height = max(y2 - y1, 0.1)  # Minimum height
        rect = None

        if label.startswith('C'):
            rect = Rectangle((x1, y1), width, height,
                             facecolor='#ebf3fb', edgecolor='black', linewidth=1.0, zorder=1)
            ax.text(x1 + width / 2, y1 + height / 2, label,
                    color='black', ha='center', va='center', fontsize=10)
            ax.add_patch(rect)
        if label.startswith('K'):
            rect = Rectangle((x1, y1), width, height,
                             facecolor='#f4e59a', edgecolor='black', linewidth=1.0, zorder=2)
            ax.text(x1 + width / 2, y1 + height / 2, label,
                    color='black', ha='center', va='center', fontsize=10)
            ax.add_patch(rect)
        if label.startswith('D'):
            rect = Rectangle((x1, y1), width, height,
                             facecolor='#ff9292', edgecolor='black', linewidth=1.0, zorder=2)
            ax.text(x1 + width / 2, y1 + height / 2, label,
                    color='black', ha='center', va='center', fontsize=10)
            ax.add_patch(rect)
        if label.startswith('t'):
            rect = Rectangle((x1, y1), width, height,
                             facecolor='#c7dab6', edgecolor='black', linewidth=1.0, zorder=2)
            ax.text(x1 + width / 2, y1 + height / 2, "t",
                    color='black', ha='center', va='center', fontsize=10)
            ax.add_patch(rect)

    ax.set_xlim(background[0][0]+dx, background[0][0]+dx+background[1])
    ax.set_ylim(background[0][1]+dy, background[0][1]+dy+background[2])
    ax.set_aspect('equal', 'box')
    plt.savefig('../docs/zelda_dungeon.pdf', dpi=300, bbox_inches="tight")
    plt.show()


def translate_region_specs(region_specs, dx, dy):
    dx = dx * 13
    dy = dy * 8
    for i, (bl, tr, label) in enumerate(region_specs):
        x1, y1 = bl
        x2, y2 = tr
        region_specs[i] = ([x1 + dx, y1 + dy], [x2 + dx, y2 + dy], label)


def boxes_contact(blA, trA, blB, trB):
    x1a, y1a = blA
    x2a, y2a = trA
    x1b, y1b = blB
    x2b, y2b = trB

    # If one box is completely to the left of the other
    if x2a < x1b or x2b < x1a:
        return False
    # If one box is completely above the other
    if y2a < y1b or y2b < y1a:
        return False

    # Otherwise, they overlap or touch
    return True


background = ((0, 0), 12, 7)


region_specs_room1 = [
    ([6, 0],   [6, 0], "s"),
    ([0, 6], [12, 7], "C1_R1"),
    ([0, 0], [12, 1], "C2_R1"),
    ([0, 1], [1, 6], "C3_R1"),
    ([11, 1], [12, 6], "C4_R1"),
    ([2, 5], [4, 6], "C5_R1"),
    ([8, 5], [10, 6], "C6_R1"),
    ([2, 3], [4, 4], "C7_R1"),
    ([8, 3], [10, 4], "C8_R1"),
    ([2, 1], [4, 2], "C9_R1"),
    ([8, 1], [10, 2], "C10_R1"),
    ([1, 4], [5, 5], "C11_R1"),
    ([7, 4], [11, 5], "C12_R1"),
    ([1, 2], [5, 3], "C13_R1"),
    ([7, 2], [11, 3], "C14_R1"),
    ([5, 1], [7, 6], "C15_R1")
]
# draw_room(region_specs_room1, background, 0, 0)

region_specs_room2 = [
    ([0, 0], [12, 7], "C1_R2"),
    ([8, 0], [9, 1], "K1")
]
translate_region_specs(region_specs_room2, -1, 0)
# draw_room(region_specs_room2, background, -1, 0)

region_specs_room3 = [
    ([0, 5], [12, 7], "C1_R3"),
    ([0, 2], [2, 5], "C2_R3"),
    ([4, 2], [8, 5], "C3_R3"),
    ([10, 2], [12, 5], "C4_R3"),
    ([0, 0], [12, 2], "C5_R3"),
    ([10, 1], [11, 2], "K2")
]
translate_region_specs(region_specs_room3, 1, 0)
# draw_room(region_specs_room3, background, 1, 0)

region_specs_room4 = [
    ([0, 5], [12, 7], "C1_R4"),
    ([0, 2], [5, 5], "C2_R4"),
    ([7, 2], [12, 5], "C3_R4"),
    ([0, 0], [12, 2], "C4_R4")
]
translate_region_specs(region_specs_room4, 0, 1)
# draw_room(region_specs_room4, background, 0, 1)

region_specs_room5 = [
    ([0, 5], [12, 7], "C1_R5"),
    ([0, 2], [2, 5], "C2_R5"),
    ([3, 4], [9, 5], "C3_R5"),
    ([2, 3], [10, 4], "C4_R5"),
    ([3, 2], [9, 3], "C5_R5"),
    ([10, 2], [12, 5], "C6_R5"),
    ([0, 0], [12, 2], "C7_R5"),
    ([6, 5], [7, 6], "K3")
]
translate_region_specs(region_specs_room5, 0, 2)
# draw_room(region_specs_room5, background, 0, 1)

region_specs_room6 = [
    ([0, 6], [12, 7], "C1_R6"),
    ([0, 1], [2, 6], "C2_R6"),
    ([3, 5], [9, 6], "C3_R6"),
    ([2, 2], [10, 5], "C4_R6"),
    ([3, 1], [9, 2], "C5_R6"),
    ([10, 1], [12, 6], "C6_R6"),
    ([0, 0], [12, 1], "C7_R6")
]
translate_region_specs(region_specs_room6, 1, 2)
# draw_room(region_specs_room6, background, 1, 2)

region_specs_room7 = [
    ([0, 5], [12, 7], "C1_R7"),
    ([0, 2], [5, 5], "C2_R7"),
    ([7, 2], [12, 5], "C3_R7"),
    ([0, 0], [12, 2], "C4_R7")
]
translate_region_specs(region_specs_room7, -1, 2)
# draw_room(region_specs_room7, background, -1, 2)

region_specs_room8 = [
    ([0, 4], [6, 7], "C1_R8"),
    ([6, 3], [12, 7], "C2_R8"),
    ([0, 0], [5, 4], "C3_R8"),
    ([5, 0], [12, 3], "C4_R8")
]
translate_region_specs(region_specs_room8, -1, 3)
# draw_room(region_specs_room8, background, -1, 3)

region_specs_room9 = [
    ([1, 6], [11, 7], "C1_R9"),
    ([0, 0], [1, 7], "C2_R9"),
    ([3, 5], [9, 6], "C3_R9"),
    ([11, 0], [12, 7], "C4_R9"),
    ([1, 2], [5, 5], "C5_R9"),
    ([5, 4], [7, 5], "C6_R9"),
    ([7, 2], [11, 5], "C7_R9"),
    ([5, 2], [7, 3], "C8_R9"),
    ([3, 1], [9, 2], "C9_R9"),
    ([1, 0], [11, 1], "C10_R9")
]
translate_region_specs(region_specs_room9, 0, 3)
# draw_room(region_specs_room9, background, 0, 3)

region_specs_room10 = [
    ([0, 3], [1, 4], "C1_R10"),
    ([1, 1], [2, 6], "C2_R10"),
    ([2, 5], [4, 6], "C3_R10"),
    ([3, 1], [4, 5], "C4_R10"),
    ([4, 1], [7, 2], "C5_R10"),
    ([5, 0], [7, 1], "C6_R10"),
    ([6, 2], [7, 4], "C7_R10"),
    ([5, 3], [6, 5], "C8_R10"),
    ([5, 5], [9, 6], "C9_R10"),
    ([5, 6], [7, 7], "C10_R10"),
    ([8, 1], [9, 5], "C11_R10"),
    ([10, 1], [11, 6], "C12_R10"),
    ([11, 3], [12, 4], "C13_R10"),
    ([9, 1], [10, 2], "K4")
]
translate_region_specs(region_specs_room10, 0, 4)
# draw_room(region_specs_room10, background, 0, 4)

region_specs_room11 = [
    ([0, 6], [12, 7], "C1_R11"),
    ([0, 1], [1, 6], "C2_R11"),
    ([4, 5], [8, 6], "C3_R11"),
    ([11, 1], [12, 6], "C4_R11"),
    ([2, 4], [10, 5], "C5_R11"),
    ([2, 3], [3, 4], "C6_R11"),
    ([9, 3], [10, 4], "C7_R11"),
    ([2, 2], [10, 3], "C8_R11"),
    ([4, 1], [8, 2], "C9_R11"),
    ([0, 0], [12, 1], "C10_R11"),
    ([6, 5], [7, 6], "K5")
]
translate_region_specs(region_specs_room11, 0, 5)
# draw_room(region_specs_room11, background, 0, 5)

region_specs_room12 = [
    ([0, 6], [12, 7], "C1_R12"),
    ([0, 0], [4, 6], "C2_R12"),
    ([9, 0], [12, 6], "C3_R12"),
    ([4, 5], [6, 6], "C4_R12"),
    ([7, 5], [9, 6], "C5_R12"),
    ([4, 4], [5, 5], "C6_R12"),
    ([6, 4], [7, 5], "C7_R12"),
    ([8, 4], [9, 5], "C8_R12"),
    ([5, 3], [8, 4], "C9_R12"),
    ([4, 2], [5, 3], "C10_R12"),
    ([6, 2], [7, 3], "C11_R12"),
    ([8, 2], [9, 3], "C12_R12"),
    ([4, 1], [6, 2], "C13_R12"),
    ([7, 1], [9, 2], "C14_R12"),
    ([4, 0], [9, 1], "C15_R12")
]
translate_region_specs(region_specs_room12, -1, 5)
# draw_room(region_specs_room12, background, -1, 5)

region_specs_room13 = [
    ([0, 5], [12, 7], "C1_R13"),
    ([0, 2], [2, 5], "C2_R13"),
    ([3, 4], [9, 5], "C3_R13"),
    ([10, 2], [12, 5], "C4_R13"),
    ([2, 3], [10, 4], "C5_R13"),
    ([3, 2], [9, 3], "C6_R13"),
    ([0, 0], [12, 2], "C7_R13")
]
translate_region_specs(region_specs_room13, 1, 3)
# draw_room(region_specs_room13, background, 1, 3)

region_specs_room14 = [
    ([1, 6], [11, 7], "C1_R14"),
    ([0, 0], [1, 7], "C2_R14"),
    ([11, 0], [12, 7], "C3_R14"),
    ([2, 5], [3, 6], "C4_R14"),
    ([9, 5], [10, 6], "C5_R14"),
    ([2, 3], [3, 4], "C6_R14"),
    ([9, 3], [10, 4], "C7_R14"),
    ([2, 1], [3, 2], "C8_R14"),
    ([9, 1], [10, 2], "C9_R14"),
    ([1, 4], [4, 5], "C10_R14"),
    ([5, 4], [7, 5], "C11_R14"),
    ([8, 4], [11, 5], "C12_R14"),
    ([1, 2], [4, 3], "C13_R14"),
    ([5, 2], [7, 3], "C14_R14"),
    ([8, 2], [11, 3], "C15_R14"),
    ([4, 1], [5, 6], "C16_R14"),
    ([7, 1], [8, 6], "C17_R14"),
    ([1, 0], [11, 1], "C18_R14"),
    ([8, 0], [9, 1], "K6")
]
translate_region_specs(region_specs_room14, 2, 3)
# draw_room(region_specs_room14, background, 2, 3)

region_specs_room15 = [
    ([0, 0], [7, 7], "C1_R15"),
    ([7, 1], [9, 6], "C2_R15"),
    ([9, 2], [10, 5], "C3_R15"),
    ([10, 3], [12, 4], "C4_R15")
]
translate_region_specs(region_specs_room15, 2, 4)
# draw_room(region_specs_room15, background, 2, 4)

region_specs_room16 = [
    ([0, 6], [12, 7], "C1_R16"),
    ([0, 1], [1, 6], "C2_R16"),
    ([2, 2], [10, 5], "C3_R16"),
    ([11, 1], [12, 6], "C4_R16"),
    ([5, 1], [7, 2], "C5_R16"),
    ([0, 0], [12, 1], "C6_R16"),
    ([5, 3], [7, 4], "t"),
]
translate_region_specs(region_specs_room16, 3, 4)
# draw_room(region_specs_room16, background, 3, 4)

region_specs = []
region_specs.extend(region_specs_room1)
region_specs.extend(region_specs_room2)
region_specs.extend(region_specs_room3)
region_specs.extend(region_specs_room4)
region_specs.extend(region_specs_room5)
region_specs.extend(region_specs_room6)
region_specs.extend(region_specs_room7)
region_specs.extend(region_specs_room8)
region_specs.extend(region_specs_room9)
region_specs.extend(region_specs_room10)
region_specs.extend(region_specs_room11)
region_specs.extend(region_specs_room12)
region_specs.extend(region_specs_room13)
region_specs.extend(region_specs_room14)
region_specs.extend(region_specs_room15)
region_specs.extend(region_specs_room16)

region_specs.append(([-1, 3], [0, 4], "CR1_R2"))
region_specs.append(([12, 3], [13, 4], "CR1_R3"))
region_specs.append(([5.5, 7], [6.5, 8], "D1"))
region_specs.append(([5.5, 15], [6.5, 16], "CR4_R5"))
region_specs.append(([12, 19], [13, 20], "CR5_R6"))
region_specs.append(([-1, 19], [0, 20], "CR5_R7"))
region_specs.append(([-7.5, 23], [-6.5, 24], "D2"))
region_specs.append(([-1, 27], [0, 28], "CR8_R9"))
region_specs.append(([5.5, 31], [6.5, 32], "CR9_R10"))
region_specs.append(([5.5, 39], [6.5, 40], "D3"))
region_specs.append(([-1, 43], [0, 44], "CR11_R12"))
region_specs.append(([12, 27], [13, 28], "D4"))
region_specs.append(([25, 27], [26, 28], "CR13_R14"))
region_specs.append(([31.5, 31], [32.5, 32], "D5"))
region_specs.append(([38, 35], [39, 36], "D6"))

# draw_room(region_specs, ((-14, -1), 65, 49))

# with open("../docs/labels.txt", "w") as f:
#     for i, (_, _, label) in enumerate(region_specs):
#         print(label, '  ', i, file=f)

edges = []
for i, region1 in enumerate(region_specs):
    for j, region2 in enumerate(region_specs):
        if region1 == region2:
            continue
        if region1[2].startswith('D') or region2[2].startswith('D'):
            continue
        if boxes_contact(region1[0], region1[1], region2[0], region2[1]):
            edges.append((i, j))

# with open("../docs/edges.txt", "w") as f:
#     for (u, v) in edges:
#         print('(', u, ', ', v, ')', file=f)

region_dict = dict()
for i, region in enumerate(region_specs):
    region_dict[region[2]] = i

task_dict = {17: [140, 1, 27],
             23: [144, 43, 50],
             35: [147, 70, 84],
             74: [149, 54, 102],
             85: [151, 108, 127],
             126: [152, 130, 132]}

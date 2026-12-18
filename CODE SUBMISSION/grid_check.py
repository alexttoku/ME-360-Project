"""Compare the same inputs at two angular resolutions."""

import csv
from stewart import find_poses, new_checks


def compare_grids(filename, parameter, cases):
    # A case contains the parameter value, lengths, geometry and expected
    # number of poses recovered by division on the finer grid.
    with open(filename, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow([parameter, "angles", "pose_count", "max_length_error",
                         "skipped_D", "refined", "note"])
        for value, lengths, geo, expected in cases:
            for n in [20001, 400001]:
                checks = new_checks()
                poses = find_poses(lengths, geo, n, checks)
                note = ""
                if checks["skipped_D"]:
                    note = "D near zero. See separate circle calculation."
                elif len(poses) != expected:
                    note = "Close pair missed by default scan"
                writer.writerow([value, n, len(poses), checks["max_error"],
                                 checks["skipped_D"], checks["refined"], note])
                if len(poses) != expected:
                    known_dip = parameter == "x1" and value in [2.9999, 3.0001]
                    if not (known_dip and n == 20001 and len(poses) == 4):
                        raise AssertionError(f"Check {parameter} = {value} in {filename}")
    print("Grid comparison saved to", filename)

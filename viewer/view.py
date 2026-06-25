# Interactive Open3D viewer for the bundle adjustment result.
# Reads scene.ply (written by the C++ program) and opens a 3D window.
# Visualization only - none of the bundle adjustment maths lives here.
#
# Run:  .venv/bin/python view.py
# Controls: drag to rotate, scroll to zoom, +/- to change point size.

import open3d as o3d

pcd = o3d.io.read_point_cloud("scene.ply")   # points + camera centers, coloured
lines = o3d.io.read_line_set("scene.ply")    # links from noisy to optimized

print(pcd)
print(lines)
print("red/orange = noisy input,  green/blue = optimized,  grey = correction")

o3d.visualization.draw_geometries(
    [pcd, lines],
    window_name="Bundle adjustment: noisy vs optimized")

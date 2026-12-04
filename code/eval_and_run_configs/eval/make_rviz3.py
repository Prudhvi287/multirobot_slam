#!/usr/bin/env python3
"""Write an RViz2 config for the 3-robot viewer (cloud_viz3.py). Fixed Frame = viz."""
import sys
out = sys.argv[1] if len(sys.argv) > 1 else 'three_robots.rviz'
COL = {'r0': '255; 0; 0', 'r1': '0; 200; 0', 'r2': '40; 120; 255'}

def topic(t, rel):
    return (f"        Topic:\n          Depth: 5\n          Durability Policy: Volatile\n"
            f"          History Policy: Keep Last\n          Reliability Policy: {rel}\n"
            f"          Value: {t}\n")

def cloud(r, kind, size):
    return (f"    - Class: rviz_default_plugins/PointCloud2\n      Name: {r} {kind}\n      Enabled: true\n"
            f"      Alpha: 1\n      Autocompute Intensity Bounds: true\n      Channel Name: intensity\n"
            f"      Color: {COL[r]}\n      Color Transformer: FlatColor\n      Decay Time: 0\n"
            f"      Invert Rainbow: false\n      Max Color: 255; 255; 255\n      Min Color: 0; 0; 0\n"
            f"      Position Transformer: XYZ\n      Selectable: true\n      Size (Pixels): 3\n"
            f"      Size (m): {size}\n      Style: Points\n      Use Fixed Frame: true\n      Use rainbow: false\n"
            + topic(f'/viz/{r}/{kind}', 'Best Effort').replace('        ', '      ', 1).replace('\n          ', '\n        '))

def path(r):
    return (f"    - Class: rviz_default_plugins/Path\n      Name: {r} path\n      Enabled: true\n"
            f"      Alpha: 1\n      Buffer Length: 1\n      Color: {COL[r]}\n      Head Diameter: 0.3\n"
            f"      Head Length: 0.2\n      Length: 0.3\n      Line Style: Billboards\n      Line Width: 0.4\n"
            f"      Offset:\n        X: 0\n        Y: 0\n        Z: 0\n      Pose Color: 255; 85; 255\n"
            f"      Pose Style: None\n      Radius: 0.03\n      Shaft Diameter: 0.1\n      Shaft Length: 0.1\n"
            f"      Value: true\n"
            f"      Topic:\n        Depth: 5\n        Durability Policy: Volatile\n        History Policy: Keep Last\n"
            f"        Reliability Policy: Reliable\n        Value: /viz/{r}/path\n")

disp = ("    - Alpha: 0.5\n      Cell Size: 10\n      Class: rviz_default_plugins/Grid\n      Color: 160; 160; 164\n"
        "      Enabled: true\n      Line Style:\n        Line Width: 0.03\n        Value: Lines\n      Name: Grid\n"
        "      Normal Cell Count: 0\n      Offset:\n        X: 0\n        Y: 0\n        Z: 0\n      Plane: XY\n"
        "      Plane Cell Count: 100\n      Reverse Line Order: false\n      Value: true\n")
for r in ('r0', 'r1', 'r2'):
    disp += cloud(r, 'map', 0.3) + cloud(r, 'scan', 0.05) + path(r)

cfg = ("Visualization Manager:\n  Class: \"\"\n  Displays:\n" + disp +
       "  Enabled: true\n  Global Options:\n    Background Color: 30; 30; 30\n    Fixed Frame: viz\n    Frame Rate: 30\n"
       "  Name: root\n  Tools:\n    - Class: rviz_default_plugins/Interact\n      Hide Inactive Objects: true\n"
       "    - Class: rviz_default_plugins/MoveCamera\n  Value: true\n  Views:\n    Current:\n"
       "      Class: rviz_default_plugins/TopDownOrthographic\n      Angle: 0\n      Invert Z Axis: false\n"
       "      Name: Current View\n      Near Clip Distance: 0.01\n      Scale: 3\n      Target Frame: <Fixed Frame>\n"
       "      Value: TopDownOrthographic (rviz_default_plugins)\n      X: 0\n      Y: 0\n    Saved: ~\n")
open(out, 'w').write(cfg)
print('wrote', out)

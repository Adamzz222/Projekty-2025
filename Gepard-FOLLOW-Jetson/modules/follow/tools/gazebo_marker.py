"""Render an actual ArUco board as small SDF surfaces on the car roof."""
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gepard_vision.detection import marker_image

MARKER_SURFACE_M = 1.412


def prepare_marker_model(source_models, runtime, marker_id=0, board_size_m=.8,
                         code_size_m=.64, dictionary="DICT_5X5_1000"):
    if not 0 < code_size_m < board_size_m:
        raise ValueError("Marker needs a positive size and white margin")
    destination = runtime / "models/follow_car"
    shutil.copytree(source_models / "follow_car", destination)
    path = destination / "model.sdf"
    tree = ET.parse(path)
    link = tree.find("model/link[@name='body']")

    def tile(name, x, y, size, color, surface):
        visual = ET.SubElement(link, "visual", name=name)
        ET.SubElement(visual, "pose").text = f"{x} {y} {surface-.001} 0 0 0"
        ET.SubElement(visual, "cast_shadows").text = "false"
        geom = ET.SubElement(visual, "geometry")
        ET.SubElement(ET.SubElement(geom, "box"), "size").text = f"{size} {size} .002"
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "lighting").text = "false"
        for name in ("ambient", "diffuse", "emissive"):
            ET.SubElement(material, name).text = color

    tile("marker_board", 0, 0, board_size_m, "1 1 1 1", MARKER_SURFACE_M-.002)
    pattern = marker_image(marker_id, 7, dictionary)
    cell = code_size_m / 7
    for row in range(7):
        for column in range(7):
            color = "1 1 1 1" if pattern[row, column] else "0 0 0 1"
            # Viewed from above: +X is image top, +Y is image left. No mirror.
            tile(f"marker_{row}_{column}", (3-row)*cell, (3-column)*cell,
                 cell, color, MARKER_SURFACE_M)
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path


def write_printable_board(destination, marker_id=0):
    """Exact 800 mm SVG, 640 mm black-bordered marker, 80 mm white margin."""
    pattern = marker_image(marker_id, 7)
    root = ET.Element("svg", xmlns="http://www.w3.org/2000/svg", width="800mm", height="800mm", viewBox="0 0 800 800")
    ET.SubElement(root, "rect", width="800", height="800", fill="white")
    for r in range(7):
        for c in range(7):
            if not pattern[r, c]:
                ET.SubElement(root, "rect", x=str(80+c*640/7), y=str(80+r*640/7),
                              width=str(640/7), height=str(640/7), fill="black")
    ET.ElementTree(root).write(destination, encoding="utf-8", xml_declaration=True)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_printable_board(args.output)
    print(args.output)

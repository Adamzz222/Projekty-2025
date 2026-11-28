"""Check that the printable SVG has the dimensions and bits used by the camera."""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np

from gepard_landing.vision import DEFAULT_MARKERS


class PrintedBoardTest(unittest.TestCase):
    def test_board_layout_matches_the_detector_at_print_scale(self):
        path = Path(__file__).resolve().parents[1] / "assets" / "aruco-landing-80cm.svg"
        svg = ET.parse(path).getroot()
        self.assertEqual((svg.get("width"), svg.get("height")), ("800mm", "800mm"))
        self.assertEqual(svg.get("viewBox"), "0 0 800 800")
        self.assertEqual(len(DEFAULT_MARKERS), 1)
        marker = DEFAULT_MARKERS[0]
        self.assertEqual((marker.marker_id, marker.code_size_m), (0, 0.64))
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
        if hasattr(cv2.aruco, "generateImageMarker"):
            expected = cv2.aruco.generateImageMarker(dictionary, marker.marker_id, 7)
        else:
            expected = cv2.aruco.drawMarker(dictionary, marker.marker_id, 7)

        cell_mm = marker.code_size_m * 1000 / 7
        margin_mm = (800 - cell_mm * 7) / 2
        actual = np.full((7, 7), 255, np.uint8)
        for rect in svg.findall("{http://www.w3.org/2000/svg}rect"):
            if rect.get("fill") == "white":
                continue
            self.assertEqual(rect.get("fill"), "black")
            self.assertAlmostEqual(float(rect.get("width")), cell_mm)
            self.assertAlmostEqual(float(rect.get("height")), cell_mm)
            col = (float(rect.get("x")) - margin_mm) / cell_mm
            row = (float(rect.get("y")) - margin_mm) / cell_mm
            self.assertAlmostEqual(col, round(col))
            self.assertAlmostEqual(row, round(row))
            self.assertTrue(0 <= round(col) < 7 and 0 <= round(row) < 7)
            actual[round(row), round(col)] = 0
        np.testing.assert_array_equal(actual, expected)

import unittest

from hailo_camera_smoke import letterbox_geometry, person_boxes


class HailoBoxTests(unittest.TestCase):
    def classes(self, people):
        return [people] + [[] for _ in range(79)]

    def test_landscape_letterbox_and_yxyx_mapping(self):
        self.assertEqual((640, 480, 0, 80), letterbox_geometry(640, 480))
        # Original rectangle x=160..480, y=120..360 after 80px vertical padding.
        result = person_boxes(self.classes([[200/640, .25, 440/640, .75, .9]]), 640, 480, .5)
        self.assertEqual([(160, 120, 480, 360, .9)], result)

    def test_portrait_padding_removed(self):
        result = person_boxes(self.classes([[.25, 200/640, .75, 440/640, .8]]), 480, 640, .5)
        self.assertEqual([(120, 160, 360, 480, .8)], result)

    def test_empty_people_and_other_class_ignored(self):
        classes = self.classes([])
        classes[1] = [[0, 0, 1, 1, .99]]
        self.assertEqual([], person_boxes(classes, 640, 480, .5))

    def test_low_confidence_and_padding_only_boxes_removed(self):
        rows = [[.2, .2, .8, .8, .49], [0, .1, .1, .9, .9]]
        self.assertEqual([], person_boxes(self.classes(rows), 640, 480, .5))

    def test_boundary_clipping(self):
        self.assertEqual([(0, 0, 639, 479, .9)], person_boxes(
            self.classes([[-.1, -.1, 1.1, 1.1, .9]]), 640, 480, .5))

    def test_invalid_outputs_fail_explicitly(self):
        for rows in ([[0, 0, 1, 1]], [[0, 0, 1, 1, float('nan')]], [[0, 0, 1, 1, 2]]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                person_boxes(self.classes(rows), 640, 480, .5)
        with self.assertRaises(ValueError):
            person_boxes([], 640, 480, .5)


if __name__ == "__main__":
    unittest.main()

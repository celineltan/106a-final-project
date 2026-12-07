"""Make printable ArUco tags 1-8 (DICT_5X5_250), one PNG each, in ./tags/.

    python tools/make_tags.py [first_id] [last_id]

Print at 100% scale (no "fit to page"), then measure the BLACK square with a ruler
and pass that size to the detector: -p tag_size:=0.04 (meters).
"""
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                'src', 'planning'))
from planning.tag_geometry import tag_image  # noqa: E402

first = int(sys.argv[1]) if len(sys.argv) > 1 else 1
last = int(sys.argv[2]) if len(sys.argv) > 2 else 8
os.makedirs('tags', exist_ok=True)
for i in range(first, last + 1):
    img = tag_image(i)
    cv2.putText(img, f'button {i}', (20, 36), cv2.FONT_HERSHEY_SIMPLEX, 1.0, 0, 2)
    cv2.imwrite(f'tags/tag_{i}.png', img)
print(f'wrote tags/tag_{first}.png ... tags/tag_{last}.png')

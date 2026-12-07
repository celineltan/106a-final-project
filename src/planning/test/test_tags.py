import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
if not hasattr(cv2, 'aruco'):
    pytest.skip('needs opencv-contrib', allow_module_level=True)

from planning.tag_geometry import TagDetector, tag_center, tag_image  # noqa: E402

K = np.array([[900.0, 0, 640], [0, 900.0, 360], [0, 0, 1]])
SIZE = 0.04


def render(tag_id, center, euler):
    """Camera image of a tag of SIZE meters at `center` rotated by `euler` (rx, ry)."""
    pixels = 400
    marker = tag_image(tag_id, pixels)
    border = pixels // 5
    rx, ry = euler
    rot = cv2.Rodrigues(np.array([rx, ry, 0.0]))[0]
    half = SIZE / 2 * (pixels + 2 * border) / pixels  # includes the white border
    # camera y points down, so the tag's top edge has negative y
    obj = np.array([[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0]])
    cam = (rot @ obj.T).T + center
    proj = (K @ cam.T).T
    dst = (proj[:, :2] / proj[:, 2:]).astype(np.float32)
    w = pixels + 2 * border
    src = np.array([[0, 0], [w, 0], [w, w], [0, w]], np.float32)
    warp = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(marker, warp, (1280, 720), borderValue=255)


@pytest.mark.parametrize('euler', [(0.0, 0.0), (0.3, -0.2)])
def test_detects_id_and_recovers_position(euler):
    center = np.array([0.05, -0.03, 0.45])
    image = render(5, center, euler)
    tags = TagDetector().detect(image)
    assert list(tags) == [5]
    found = tag_center(tags[5], SIZE, K, np.zeros(5))
    np.testing.assert_allclose(found, center, atol=0.004)


def test_no_tags_in_blank_image():
    assert TagDetector().detect(np.full((720, 1280), 255, np.uint8)) == {}

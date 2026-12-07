"""ArUco tag detection and pose, for OpenCV 4.x old and new APIs. No ROS imports."""
import cv2
import numpy as np


class TagDetector:
    def __init__(self, dictionary='DICT_5X5_250'):
        aruco = cv2.aruco
        self._aruco = aruco
        self._dictionary = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
        if hasattr(aruco, 'ArucoDetector'):
            params = aruco.DetectorParameters()
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX  # sharper corners, better depth
            self._detector = aruco.ArucoDetector(self._dictionary, params)
            self._params = None
        else:  # OpenCV < 4.7, as on the lab computers
            self._detector = None
            self._params = aruco.DetectorParameters_create()
            self._params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX

    def detect(self, gray):
        """{tag id: (4, 2) corner pixels, clockwise from the tag's top-left}."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = self._aruco.detectMarkers(gray, self._dictionary,
                                                        parameters=self._params)
        if ids is None:
            return {}
        return {int(i): np.asarray(c, float).reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def square_points(size):
    h = size / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)


def tag_center(corners, size, camera_matrix, distortion):
    """Tag center in the camera optical frame (meters), or None if the pose fails."""
    ok, _rvec, tvec = cv2.solvePnP(square_points(size), np.asarray(corners, np.float32),
                                   np.asarray(camera_matrix, float),
                                   np.asarray(distortion, float),
                                   flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return tvec.ravel() if ok else None


def tag_image(tag_id, pixels=400, dictionary='DICT_5X5_250'):
    """A printable tag with a white quiet zone."""
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
    if hasattr(aruco, 'generateImageMarker'):
        img = aruco.generateImageMarker(d, tag_id, pixels)
    else:
        img = aruco.drawMarker(d, tag_id, pixels)
    return cv2.copyMakeBorder(img, pixels // 5, pixels // 5, pixels // 5, pixels // 5,
                              cv2.BORDER_CONSTANT, value=255)

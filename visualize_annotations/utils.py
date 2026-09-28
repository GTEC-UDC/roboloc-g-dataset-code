import cmath
import json

import numpy as np
import math
import cv2
import random
from numba import jit


def resize_image_asp_ratio(img, maxwidth, maxheight):
    xscale = maxwidth / img.shape[1]
    yscale = maxheight / img.shape[0]
    scale = min(xscale, yscale)
    dims = (round(img.shape[1] * scale), round(img.shape[0] * scale))
    return cv2.resize(img, dims)


def add_rect_with_text(img_bgr, bbox, label=None, color_bgra=None, thickness=None, text_pos=None, text_color=(0, 0, 0)):
    (x0, y0, x1, y1) = bbox.to_xyxy()
    color_bgra = color_bgra or [random.randint(0, 255) for _ in range(3)]
    if len(color_bgra) == 3:
        color_bgra = tuple(color_bgra) + (0,)
    thickness = thickness or int(round(0.002 * max(img_bgr.shape[:2])))  # line thickness

    img_bgr = cv2.rectangle(img_bgr, (x0, y0), (x1, y1), color_bgra, thickness=thickness)

    if label and label != "":
        font_scale = float(thickness) / 3
        font_thick = max(thickness - 1, 1)
        t_size, baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fontScale=font_scale, thickness=font_thick)
        # t_size = t_size[0], t_size[1] + baseline

        (x_t, y_t) = (x0, y0)
        if text_pos and text_pos != "" and text_pos.upper() != "TOP":
            if text_pos.upper() == "DOWN":
                (x_t, y_t) = (x0, y1)
            elif text_pos.upper() == "CENTER":
                (x_t, y_t) = (int((x0 + x1) / 2 - t_size[0] / 2), int((y0 + y1) / 2 + t_size[1] / 2))

        img_bgr = cv2.rectangle(img_bgr, (x_t, y_t), (x_t + t_size[0], y_t - t_size[1] - 3), color_bgra, -1)  # filled
        img_bgr = cv2.putText(img_bgr, label, (x_t, y_t - 2), cv2.FONT_HERSHEY_SIMPLEX, font_scale, text_color,
                              thickness=font_thick,
                              lineType=cv2.LINE_AA)
    return img_bgr


def append_objs_to_img(cv2_im, objs, labels={}, color_bgra=(0, 255, 0, 100), thickness=None):
    for obj in objs:
        bbox = BBox(tlbr=obj['bounding_box'], is_relative=True, img_shape=cv2_im.shape)
        percent = int(100 * obj['score'])
        label_id = obj['class_id']
        if label_id in labels:
            label = '%d%% %s' % (percent, labels[obj['class_id']])
        else:
            label = '%d%% %s' % (percent, 'id:' + str(int(label_id)))

        cv2_im = add_rect_with_text(cv2_im, bbox, label, color_bgra, thickness)

    return cv2_im


def letterbox_image(image, size):
    '''resize image with unchanged aspect ratio using padding'''
    iw, ih = image.shape[0:2][::-1]
    w, h = size
    scale = min(w / iw, h / ih)
    nw = int(iw * scale)
    nh = int(ih * scale)
    image = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_CUBIC)
    new_image = np.zeros((size[1], size[0], 3), np.uint8)
    new_image.fill(128)
    dx = (w - nw) // 2
    dy = (h - nh) // 2
    new_image[dy:dy + nh, dx:dx + nw, :] = image
    return new_image


def iou(bbox1, bbox2):
    # Intersection over union calculation. Bounding boxes in format: x1, y1, x2, y2

    (ax1, ay1, ax2, ay2) = bbox1
    (bx1, by1, bx2, by2) = bbox2

    # intersection size
    inters_size = max(0, min(ax2, bx2) - max(ax1, bx1)) * max(0, min(ay2, by2) - max(ay1, by1))
    if inters_size == 0:
        return 0

    union_size = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inters_size

    return inters_size / union_size


class BBox:
    def __init__(self, tlbr=None, xywh=None, xyxy=None, is_relative=False, img_shape=None):
        assert tlbr is not None or xywh is not None or xyxy is not None
        if is_relative:
            assert img_shape is not None

        if xywh is not None:  # x, y, width, height
            self.xywh = xywh
        elif tlbr is not None:  # top, left, bottom, right
            (top, left, bottom, right) = tlbr
            self.xywh = (left, top, right - left, bottom - top)
        elif xyxy is not None:
            (x1, y1, x2, y2) = xyxy
            if x1 > x2 or y1 > y2:
                print(f'BBox: Warning. xyxy input unordered: {xyxy}')
                (x1, y1, x2, y2) = (min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2))
            self.xywh = (x1, y1, x2 - x1, y2 - y1)

        self.img_shape = img_shape
        if is_relative:
            (H, W) = img_shape[:2]
            (x, y, w, h) = self.xywh
            self.xywh = (float(x * W), float(y * H), float(w * W), float(h * H))

    def to_BBox(self, coverage_factor=0.0):
        return BBox(xywh=self.xywh, img_shape=self.img_shape)

    def scale_shape(self, new_img_shape):
        assert self.img_shape is not None
        (H, W) = self.img_shape[:2]
        (nH, nW) = new_img_shape[:2]
        (x, y, w, h) = self.xywh
        self.xywh = (float(x*nW/W), float(y*nH/H), float(w*nW/W), float(h*nH/H))
        self.img_shape = new_img_shape
        return self

    def to_xywh(self):
        (x, y, w, h) = self.xywh
        return (round(x), round(y), round(w), round(h))

    def to_tlbr(self):
        (x, y, w, h) = self.xywh
        return (round(y), round(x), round(y + h), round(x + w))

    def to_tlbr_rel(self):
        assert self.img_shape is not None
        (H, W) = self.img_shape[:2]
        (x, y, w, h) = self.xywh
        return (y / H, x / W, (y + h) / H, (x + w) / W)

    def to_xyxy(self):
        (x, y, w, h) = self.xywh
        return (round(x), round(y), round(x + w), round(y + h))

    def to_xyxy_rel(self):
        assert self.img_shape is not None
        (H, W) = self.img_shape[:2]
        (x, y, w, h) = self.xywh
        return (x / W, y / H, (x + w) / W, (y + h) / H)

    def iou(self, bbox2):
        return iou(self.to_xyxy(), bbox2.to_xyxy())

    def get_top_center(self):
        (x, y, w, h) = self.xywh
        return round(x + w / 2), round(y)

    def get_bottom_center(self):
        (x, y, w, h) = self.xywh
        return round(x + w / 2), round(y + h)

    def get_center_pos(self):
        (x, y, w, h) = self.xywh
        return round(x + w / 2), round(y + h / 2)

    def plot(self, img_bgr, label=None, color_bgr=None, thickness=None, text_pos=None, text_color=(0, 0, 0)):
        return add_rect_with_text(img_bgr, self, label, color_bgr, thickness, text_pos, text_color)

    def area(self):
        (x, y, w, h) = self.xywh
        return round(w) * round(h)


def shadow_text(cv2_im, x, y, text, fontScale=0.5):
    cv2_im = cv2.putText(cv2_im, text, (x, y),
                         cv2.FONT_HERSHEY_SIMPLEX, fontScale, (0, 0, 0), math.ceil(fontScale * 3))
    cv2_im = cv2.putText(cv2_im, text, (x, y),
                         cv2.FONT_HERSHEY_SIMPLEX, fontScale, (255, 255, 255), math.ceil(fontScale * 2))



@jit(nopython=True)
def is_point_in_polygon(xy: (float, float), poly) -> bool:
    """Determine if the point is in the polygon.
    Args:
      xy -- The (x, y) coordinates of point.
      poly -- a list of tuples [(x, y), (x, y), ...]
    Returns:
      True if the point is in the path.
    """
    x, y = xy
    num = len(poly)
    j = num - 1
    c = False
    for i in range(num):
        if ((poly[i][1] > y) != (poly[j][1] > y)) and (
                x < poly[i][0] + (poly[j][0] - poly[i][0]) * (y - poly[i][1]) / (poly[j][1] - poly[i][1])):
            c = not c
        j = i
    return c


def distance_to_segment(point, line_start, line_end):
    """Returns the distance and the closest point of the line to the point """
    line_vec = np.array(line_end) - line_start
    pnt_vec = np.array(point) - line_start
    line_len = np.linalg.norm(line_vec)
    t = np.dot(line_vec / line_len, pnt_vec / line_len)
    t = np.clip(t, 0.0, 1.0)
    nearest = line_vec * t
    dist = np.linalg.norm(nearest - pnt_vec)
    nearest = nearest + line_start
    return dist, nearest


def nearest_point_in_polygon(point, poly):
    """Determine the point in the polygon that is closest to the point.
    Args:
      xy -- The (x, y) coordinates of point.
      poly -- a list of tuples [(x, y), (x, y), ...]
    """
    num = len(poly)
    min_dist = math.inf
    closest_point = None
    j = num - 1
    for i in range(num):
        dist, nearest = distance_to_segment(point, poly[j], poly[i])
        if dist < min_dist:
            min_dist = dist
            closest_point = nearest
        j = i
    return closest_point


# http://geomalgorithms.com/a05-_intersect-1.html
@jit(nopython=True)
def segment_intersect(a, b):
    a1, a2 = a #np.array(a)
    b1, b2 = b #np.array(b)
    u = a2 - a1
    v = b2 - b1
    w = a1 - b1
    v_p = np.array([-v[1], v[0]])  # Perp. vector
    denom = np.dot(v_p, u)
    if abs(denom) < 0.00000001:  # Parallel lines
        # Ignoring the overlap case
        return None
    num = - np.dot(v_p, w)
    s = num / denom
    intersect_point = s * u + a1
    if s < 0 or s > 1:  # Outside segment
        return None
    u_p = np.array([-u[1], u[0]])  # Perp. vector
    t = - np.dot(u_p, w) / denom
    if t < 0 or t > 1:  # Outside segment
        return None
    return intersect_point


#@jit(nopython=False)
def line_intersect_polygon(line_start, line_end, poly):
    """Determine the point in the polygon that intersects with the line. Returns the point closest to line_start
    Args:
      line_start -- line start coords.
      line_end -- line end coords.
      poly -- a list of tuples [(x, y), (x, y), ...]
    """
    line = np.array([line_start, line_end])
    num = len(poly)
    min_dist = math.inf
    closest_point = None
    j = num - 1
    for i in range(num):
        inters = segment_intersect(line, np.array([poly[j], poly[i]]))
        if inters is not None:
            dist = np.linalg.norm(inters - line_start)
            if dist < min_dist:
                min_dist = dist
                closest_point = inters
        j = i
    return closest_point


def mean_central_point(points):
    arr = np.array(points)
    length = arr.shape[0]
    sum_x = np.sum(arr[:, 0])
    sum_y = np.sum(arr[:, 1])
    return sum_x/length, sum_y/length

def plot_polygon(image, poly, color, thickness=None, transform_fun=None):
    if transform_fun:
        poly = np.array(list(map(transform_fun, poly)))
    poly = np.array(poly)
    return cv2.polylines(image, [poly], True, color, thickness=thickness)
    #return cv2.fillConvexPoly(image, poly, color)
    # num = len(poly)
    # j = num - 1
    # for i in range(num):
    #     image = cv2.line(image, transform_fun(poly[j]), transform_fun(poly[i]), color, thickness=thickness)
    #     j = i
    # return image

def plot_filled_polygon(image, poly, color, transform_fun=None):
    if transform_fun:
        poly = np.array(list(map(transform_fun, poly)))
    poly = np.array(poly)
    return cv2.fillConvexPoly(image, poly, color)

def rotate_2d(point, angle_rad, center=(0, 0)):
    cent = complex(center[0], center[1])
    res = cmath.rect(1, angle_rad) * (complex(point[0], point[1]) - cent) + cent
    return res.real, res.imag
    # c = math.cos(angle_rad)
    # s = math.sin(angle_rad)
    # rot_mat = np.array([[c, -s], [s, c]])
    # return np.matmul(rot_mat, np.vstack(point) - np.vstack(center)) + np.vstack(center)


class RBBox:
    def __init__(self, center_pos, wh, angle_rad=0, is_relative=False, img_shape=None):
        if is_relative:
            assert img_shape is not None

        self.center_pos = center_pos
        self.wh = wh
        self.angle_rad = angle_rad
        self.img_shape = img_shape
        if is_relative:
            (H, W) = img_shape[:2]
            (x, y) = self.center_pos
            (w, h) = self.wh
            self.center_pos = (float(x * W), float(y * H))
            self.wh = (float(w * W), float(h * H))
        self.poly = self.polygon()
        # Rotate the list so the first point has the lowest values (top left)
        rot_ind = self.poly.index(min(self.poly, key=lambda p: p[0] + p[1]))
        self.poly = self.poly[rot_ind:] + self.poly[:rot_ind]

    def to_BBox(self, coverage_factor=0.0):
        """
        Returns a non-rotated BBox
        @param coverage_factor: If 0, the RBBox is just unrotated. If 1, the outer BBox is returned, i.e., the min. and
                                max. values of the rotated BBox.
        """
        assert 0.0 <= coverage_factor <= 1.0
        if self.angle_rad > 20*math.pi/180:
            print('Warning! RBBox.to_BBox: angle > 20.', self.angle_rad*180/math.pi, self.wh)
        xy = [self.center_pos[0] - self.wh[0]/2, self.center_pos[1] - self.wh[1]/2]
        rotated_bbox = BBox(xywh=(xy + list(self.wh)), img_shape=self.img_shape)
        if coverage_factor == 0.0:
            return rotated_bbox
        np_poly = np.asarray(self.poly)
        (min_x, min_y) = np_poly.min(axis=0)
        (max_x, max_y) = np_poly.max(axis=0)
        out_bbox = BBox(xyxy=[min_x, min_y, max_x, max_y], img_shape=self.img_shape)
        if coverage_factor == 1.0:
            return out_bbox
        # Weighted average of the two BBoxes
        xyxy = np.asarray(rotated_bbox.to_xyxy())*(1-coverage_factor) + np.asarray(out_bbox.to_xyxy())*coverage_factor
        return BBox(xyxy=xyxy, img_shape=self.img_shape)


    def polygon(self):
        x, y = self.center_pos
        w, h = self.wh
        # clockwise
        poly = [-w / 2 - 1j * h / 2, w / 2 - 1j * h / 2, w / 2 + 1j * h / 2, -w / 2 + 1j * h / 2]
        rot = cmath.rect(1, self.angle_rad)
        return [(x + c.real, y + c.imag) for c in map(lambda c: c * rot, poly)]

    def polygon_r(self):
        return list(map(lambda p: (round(p[0]), round(p[1])), self.poly))

    def get_top_center(self):
        return round((self.poly[0][0] + self.poly[1][0]) / 2), round((self.poly[0][1] + self.poly[1][1]) / 2)

    def get_bottom_center(self):
        return round((self.poly[2][0] + self.poly[3][0]) / 2), round((self.poly[2][1] + self.poly[3][1]) / 2)

    def get_center_pos(self):
        return self.center_pos

    def plot(self, img_bgr, label=None, color_bgr=None, thickness=None, text_pos=None, text_color=(0, 0, 0)):
        color_bgr = color_bgr or [random.randint(0, 255) for _ in range(3)]
        thickness = thickness or int(round(0.002 * max(img_bgr.shape[:2])))  # line thickness

        poly = self.polygon_r()
        img_bgr = plot_polygon(img_bgr, poly, color_bgr, thickness=thickness)

        if label and label != "":
            font_scale = float(thickness) / 3
            font_thick = max(thickness - 1, 1)
            t_size, baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fontScale=font_scale,
                                               thickness=font_thick)
            # t_size = t_size[0], t_size[1] + baseline
            (x_t, y_t) = poly[0]  # top left
            if text_pos and text_pos != "" and text_pos.upper() != "TOP":
                if text_pos.upper() == "DOWN":
                    (x_t, y_t) = poly[-1]
                elif text_pos.upper() == "CENTER":
                    (x_t, y_t) = (int(self.center_pos[0] - t_size[0] / 2), int(self.center_pos[1] + t_size[1] / 2))

            img_bgr = cv2.rectangle(img_bgr, (x_t, y_t), (x_t + t_size[0], y_t - t_size[1] - 3), color_bgr,
                                    -1)  # filled
            img_bgr = cv2.putText(img_bgr, label, (x_t, y_t - 2), cv2.FONT_HERSHEY_SIMPLEX, font_scale, text_color,
                                  thickness=font_thick,
                                  lineType=cv2.LINE_AA)
        return img_bgr


def pose_center(pose, threshold=0.4):
    sum_x, sum_y = 0, 0
    num_points = 0
    for kp_type, keypoint in pose.keypoints.items():
        if keypoint.score < threshold:
            continue
        x, y = keypoint.point.x, keypoint.point.y
        sum_x += x
        sum_y += y
        num_points += 1
    if num_points == 0:
        return 0, 0
    center_p = np.array([sum_x, sum_y]) / num_points
    return center_p


def vanishing_point_angle(point, vanishing_point):
    """ Returns the angle with respect the y-axis in radians.
    Negative values represent that the object is seen tilted to the left"""
    c = np.array(point) - vanishing_point
    angle = math.pi / 2 + math.atan2(c[1], c[0])
    return angle


def draw_centered_text(img_bgr, label, pos_xy, color=None, font_scale=None, thickness=None):
    color = color or [random.randint(0, 255) for _ in range(3)]

    t_size, baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, fontScale=font_scale,
                                       thickness=thickness)
    # t_size = t_size[0], t_size[1] + baseline
    (x_t, y_t) = (int(pos_xy[0] - t_size[0] / 2), int(pos_xy[1] + t_size[1] / 2))

    img_bgr = cv2.putText(img_bgr, label, (x_t, y_t), cv2.FONT_HERSHEY_SIMPLEX, font_scale, color,
                          thickness=thickness,
                          lineType=cv2.LINE_AA)
    return img_bgr



class NumpyEncoder(json.JSONEncoder):
    """ Special json encoder for numpy types """
    def default(self, obj):
        if isinstance(obj, np.integer):
            return int(obj)
        elif isinstance(obj, np.floating):
            return float(obj)
        elif isinstance(obj, np.ndarray):
            return obj.tolist()
        return json.JSONEncoder.default(self, obj)

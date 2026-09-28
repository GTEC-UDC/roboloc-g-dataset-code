# -*- coding: utf-8 -*-

import os

import cv2
import numpy as np
import json

from calibration import FourPointsCalibrator, OpenCVCalibrator, ProjectionMatrixCalibrator, OpenCVCalibration
from utils import is_point_in_polygon, nearest_point_in_polygon, line_intersect_polygon


class NodeConfig:
    def __init__(self, config_file_path):
        print(f"Reading {config_file_path} node configuration.")

        with open(config_file_path) as file:
            pj = json.load(file)

        self.IP = pj['IP']
        self.name = pj['name']
        self.position = np.array(pj['position']) if pj['position'] is not None else None

        self.img_dims = np.array([pj['image']['width'], pj['image']['height']])

        self.distortion = False
        if 'distortion' in pj['calibration']:
            assert isinstance(pj['calibration']['distortion'], bool)
            self.distortion = pj['calibration']['distortion']
        self.fisheye_model = False
        if 'fisheye_model' in pj['calibration']:
            assert isinstance(pj['calibration']['fisheye_model'], bool)
            self.fisheye_model = pj['calibration']['fisheye_model']
        # Coordinates orientation: https://en.wikipedia.org/wiki/Right-hand_rule#Coordinates
        self.map_coord_direction = 'right-handed'
        if 'map_coord_direction' in pj['calibration']:
            self.map_coord_direction = pj['calibration']['map_coord_direction']
            assert self.map_coord_direction in ['right-handed', 'left-handed'], f'Invalid map_coord_direction: {self.map_coord_direction}'
        self.pos_sign = np.array([1,1,1]) if self.map_coord_direction == 'right-handed' else np.array([1,1,-1])

        intr_mtx = None
        if "intr_mtx" in pj['calibration']:
            intr_mtx = np.array(pj['calibration']["intr_mtx"])
            if intr_mtx.size == 0:
                intr_mtx = None

        dist_coeffs = None
        if "dist_coeffs" in pj['calibration']:
            dist_coeffs = np.array(pj['calibration']["dist_coeffs"])
            if dist_coeffs.size == 0:
                dist_coeffs = None

        rvecs = None
        if "rvec" in pj['calibration']:
            rvec = np.array(pj['calibration']["rvec"])
            if rvec.size == 3:
                rvecs = np.expand_dims(rvec, axis=0)
        tvecs = None
        if "tvec" in pj['calibration']:
            tvec = np.array(pj['calibration']["tvec"])
            if tvec.size == 3:
                tvecs = np.expand_dims(tvec, axis=0)

        safe_distortion = True
        if "safe_distortion" in pj['calibration']:
            safe_distortion = pj['calibration']["safe_distortion"]
            assert isinstance(safe_distortion, bool)

        calib_flags = 0
        if "calib_flags" in pj['calibration']:
            calib_flags = pj['calibration']["calib_flags"]
            # calib_flags is a list of strings: ["FIX_K2", "FIX_K3", ...]
            # convert the string list to the OpenCV calibration flags
            if calib_flags is not None:
                flags = 0
                for str_flag in calib_flags:
                    flags |= getattr(cv2, "CALIB_" + str_flag)
                calib_flags = flags

        if 'pixel_pos' in pj['calibration']:
            self.pixel_pos = np.array(pj['calibration']['pixel_pos'])
            self.map_pos = np.array(pj['calibration']['map_pos'])
            assert self.pixel_pos.shape[0] >= 4
            assert self.pixel_pos.shape[1] == 2
            assert self.map_pos.shape[0] >= 4
            assert 2 <= self.map_pos.shape[1] <= 3
            assert self.pixel_pos.shape[0] == self.map_pos.shape[0]
            if self.map_pos.shape[0] == 4 and intr_mtx is None and dist_coeffs is None and not self.distortion:
                if self.map_pos.shape[1] == 2:
                    self.map_pos = np.hstack([self.map_pos, np.zeros((4,1))])
                self.calibrator = FourPointsCalibrator(self.map_pos, self.pixel_pos, self.img_dims)
            else:
                map_pos = self.map_pos.copy()
                map_pos *= self.pos_sign
                cam_pos_3d = self.position.squeeze() * self.pos_sign if self.position is not None else None
                self.calibrator = OpenCVCalibrator(
                    map_pos, self.pixel_pos, self.img_dims, estimate_distortion=self.distortion,
                    fisheye_model=self.fisheye_model, cam_pos_3d=cam_pos_3d, intr_mtx=intr_mtx, dist_coeffs=dist_coeffs,
                    flags=calib_flags, safe_distortion=safe_distortion
                )
        elif 'P_mat' in pj['calibration']:
            P = np.array(pj['calibration']['P_mat'])
            assert P.shape == (3, 4)
            self.calibrator = ProjectionMatrixCalibrator(P, self.img_dims)
            cameraMatrix, rotMatrix, transVect, rotMatrixX, rotMatrixY, rotMatrixZ, eulerAngles = cv2.decomposeProjectionMatrix(P)
            assert np.allclose(cv2.convertPointsFromHomogeneous(transVect.T) * self.pos_sign, self.position),\
                f'Estimated camera position: {cv2.convertPointsFromHomogeneous(transVect.T) * self.pos_sign} vs {self.position}'
        elif 'homography' in pj['calibration']:
            self.homography = np.array(pj['calibration']['homography'])
            assert self.homography.shape == (3, 3)
            pixel_pos = np.atleast_2d([[0, 0], [self.img_dims[0], 0], [self.img_dims[0], self.img_dims[1]], [0, self.img_dims[1]]])
            map_pos = (self.homography @ np.vstack([pixel_pos.T, [1,1,1,1]])).T
            map_pos = map_pos[:, :2] / map_pos[:, 2:3]
            map_pos = np.hstack([map_pos, np.zeros((4, 1))])
            self.calibrator = FourPointsCalibrator(map_pos, pixel_pos, self.img_dims)
            calib_homography = self.calibrator.get_homography_matrix(self.img_dims)

            assert np.allclose(calib_homography, self.homography),\
                f'Estimated homography: {calib_homography} vs {self.homography}'
        elif intr_mtx is not None and rvecs is not None and tvecs is not None:
            cam_pos_3d = self.position.squeeze() * self.pos_sign if self.position is not None else None
            self.calibrator = OpenCVCalibration(self.img_dims, intr_mtx, rvecs, tvecs, dist_coeffs=dist_coeffs,
                                                cam_pos_3d=cam_pos_3d)
        else:
            raise ValueError(f'{config_file_path}: No calibration information found')

        self.visibility_polygon = None
        if 'visibility_polygon' in pj:
            self.visibility_polygon = np.array(pj['visibility_polygon'])
            assert self.visibility_polygon.shape[1] == 2
        self.vanishing_point = None
        if 'vanishing_point' in pj:
            self.vanishing_point = np.array(pj['vanishing_point'])
            assert len(self.vanishing_point) == 2
            if hasattr(self.calibrator, "z_vanish_point") and \
                    not np.allclose(self.vanishing_point, self.calibrator.z_vanish_point, rtol=0.0001):
                print(f'WARNING: Estimated vanishing_point : {self.calibrator.z_vanish_point} vs {self.vanishing_point}')
        self.calibrator.print_calib_info()

    def img_pos_to_map_coords(self, img_pos, img_dims=None, z_coord=0):
        (_, _, z_coord) = self.pos_sign * np.array([0, 0, z_coord])

        if z_coord != 0 and isinstance(self.calibrator, FourPointsCalibrator):
            map_coords_ground = self.calibrator.img_pos_to_map_coords(img_pos, img_dims, z_coord=0)[:2]
            # We know the camera position and the z coordinate of the point, so we can compute the distance to the camera
            cam_pos_2d = self.position[:2].squeeze()
            dist_to_floor_proj = np.linalg.norm(map_coords_ground - cam_pos_2d)
            dist_to_cam = dist_to_floor_proj - z_coord * dist_to_floor_proj / self.position[2]
            pos = cam_pos_2d + dist_to_cam * (map_coords_ground - cam_pos_2d) / dist_to_floor_proj
            pos = np.hstack([pos, z_coord])
        else:
            pos = self.calibrator.img_pos_to_map_coords(img_pos, img_dims, z_coord=z_coord)

        pos *= self.pos_sign
        return pos

    def map_coords_to_img_pos(self, map_coords, img_dims=None):
        map_coords = np.array(map_coords).squeeze()
        if len(map_coords) == 2:
            map_coords *= self.pos_sign[:2]
        elif len(map_coords) == 3:
            map_coords *= self.pos_sign
        else:
            raise ValueError(f'Invalid map_coords: {map_coords}')

        if len(map_coords) == 3 and map_coords[2] != 0 and isinstance(self.calibrator, FourPointsCalibrator):
            cam_pos_2d = self.position[:2].squeeze()
            dist_to_pos_2d = np.linalg.norm(map_coords[:2] - cam_pos_2d)
            dist_to_floor_proj = dist_to_pos_2d * map_coords[2] / (self.position[2] - map_coords[2])
            map_coords = map_coords[:2] + dist_to_floor_proj * (map_coords[:2] - cam_pos_2d) / dist_to_pos_2d

        return self.calibrator.map_coords_to_img_pos(map_coords, img_dims)

    def position_is_visible(self, map_pos, tolerance=0.001):
        # Default tolerance of 1 millimeter
        map_pos = np.array(map_pos)[:2]  # Ignore z-coordinate
        visible = is_point_in_polygon(map_pos, self.visibility_polygon)
        if not visible:
            #return False, nearest_point_in_polygon(map_pos, self.visibility_polygon)
            # Returns the position of the intersection of the line between the camera and map_pos with the polygon.
            # If the visibility polygon is well defined, there should only be one intersection. If there are several
            # intersections, choose the closer to map_pos.
            new_pos = line_intersect_polygon(map_pos, self.position[0:2], self.visibility_polygon)
            if new_pos is None:
                print(f'Warning! line_intersect_polygon returned None. map_pos: {map_pos} , cam_pos: {self.position[0:2]}')
                new_pos = nearest_point_in_polygon(map_pos, self.visibility_polygon)
            if np.linalg.norm(new_pos - map_pos) <= tolerance:
                return True, new_pos
            return False, new_pos
        return True, map_pos


def list_all_node_configs(config_dir):
    """
    Returns a list with the expected names of nodes in config_dir. The files should match the pattern "Node*.json".
    The node names have the 'Node' and '.json' suffixes removed.
    """
    return [filename[4:-5] for filename in os.listdir(config_dir)
            if filename.startswith("Node") and filename.endswith(".json")]


def load_all_node_configs(config_dir):
    """ Returns a dict with {"node_name":NodeConfig, } for all the "Node*.json" files found in config_dir"""
    node_configs = {}
    for filename in os.listdir(config_dir):
        if not filename.startswith('Node') or not filename.endswith(".json"):
            continue

        conf_file = os.path.join(config_dir, filename)
        nc = NodeConfig(conf_file)
        if nc.name.lower() != filename[4:-5].lower():
            print(f"Warning: The node name {nc.name} does not match the filename {filename}")
        assert nc.name not in node_configs, f"Repeated node name {nc.name} ({conf_file}) in directory {config_dir}"
        node_configs[nc.name] = nc
    return node_configs


def test(config_dir, rtol=1e-5):
    print(f'\n\nLoading configs from {config_dir}')
    node_configs = load_all_node_configs(config_dir)

    for name, nc in node_configs.items():
        print("\n\nNode" + name + ".json")

        #if hasattr(nc.calibrator, 'P'):
        #    print(f'P: {nc.calibrator.P}')
        if hasattr(nc.calibrator, 'z_vanish_point'):
            print(f'Configured vanishing point: {nc.vanishing_point}')
            print(f'Vanishing point obtained by calibration: {nc.calibrator.z_vanish_point}')


        if hasattr(nc, 'pixel_pos'):
            pixel_pos = nc.pixel_pos
            map_pos = nc.map_pos
        else:
            pixel_pos = np.array(list(zip(np.linspace(0, nc.img_dims[0], 4), np.linspace(0, nc.img_dims[1], 4))))
            map_pos = [nc.img_pos_to_map_coords(pp) for pp in pixel_pos]

        for i in range(len(pixel_pos)):
            res = nc.img_pos_to_map_coords(pixel_pos[i], nc.img_dims, z_coord=map_pos[i][2])
            print('Obtained: ', res, '. Expected: ', map_pos[i])
            if not all(np.isclose(map_pos[i], res, rtol=rtol, atol=0.01)):
                print(f"WARNING: Low precision calibration. Error of", np.linalg.norm(map_pos[i] - res), "m")
            if not all(np.isclose(nc.map_coords_to_img_pos(res, nc.img_dims), pixel_pos[i], atol=2)):
                print(f"WARNING: Low precision calibration. Error of",
                      np.linalg.norm(nc.map_coords_to_img_pos(res, nc.img_dims) - pixel_pos[i]), "pixels")
        res = nc.img_pos_to_map_coords(nc.img_dims / 2, nc.img_dims)
        print('Map position for the central pixel: ', res)
        if not all(np.isclose(nc.map_coords_to_img_pos(res, nc.img_dims), nc.img_dims / 2)):
            print(f"WARNING: Low precision calibration. Error of",
                  np.linalg.norm(nc.map_coords_to_img_pos(res, nc.img_dims) - nc.img_dims / 2), "pixels")
        if nc.visibility_polygon is not None:
            print('Is the central pixel inside the visible polygon?', nc.position_is_visible(res))
        res = nc.img_pos_to_map_coords(nc.img_dims / 2, nc.img_dims, z_coord=1)
        print('Map position for the central pixel at 1 meter height: ', res)
        if not all(np.isclose(nc.map_coords_to_img_pos(res, nc.img_dims), nc.img_dims / 2)):
            print("WARNING: Low precision calibration. Error of",
                  np.linalg.norm(nc.map_coords_to_img_pos(res, nc.img_dims) - nc.img_dims / 2), "pixels")
        if nc.visibility_polygon is not None:
            print('Is inside the visible polygon?', nc.position_is_visible(res))


if __name__ == '__main__':
    test('uvigo_config')
    test('mct_config')
    test('camloc_config')
    test('camloc_config/S2_Narrow_cam2')
    test('icglab6_config')
    test('citic_config', rtol=0.1)

    #test('citic_radar_uwb_camera_config/cap0_3', rtol=0.1)
    test('hda_config')


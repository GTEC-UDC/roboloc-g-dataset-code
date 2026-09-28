import argparse
import itertools
import json
from typing import List

import numpy as np
import cv2

def cos(angle):
    angle_div_pi_2 = angle / (np.pi/2)
    if round(angle_div_pi_2) == angle_div_pi_2:
        ret_cos = [1.0, 0.0, -1.0, 0.0]
        return ret_cos[round(angle_div_pi_2) % 4]
    else:
        return np.cos(angle)

def sin(angle):
    angle_div_pi_2 = angle / (np.pi/2)
    if round(angle_div_pi_2) == angle_div_pi_2:
        ret_cos = [0.0, 1.0, 0.0, -1.0]
        return ret_cos[round(angle_div_pi_2) % 4]
    else:
        return np.sin(angle)

def rotate_vector(v, angle, axis=2):
    """
    Rotate a 3D vector or matrix by a given angle (in radians) around the specified axis.
    """
    cos_angle = cos(angle)
    sin_angle = sin(angle)
    if axis == 0:  # Rotate around X-axis
        rotation_matrix = np.array([[1, 0, 0],
                                    [0, cos_angle, -sin_angle],
                                    [0, sin_angle, cos_angle]])
    elif axis == 1:  # Rotate around Y-axis
        rotation_matrix = np.array([[cos_angle, 0, sin_angle],
                                    [0, 1, 0],
                                    [-sin_angle, 0, cos_angle]])
    elif axis == 2:  # Rotate around Z-axis
        rotation_matrix = np.array([[cos_angle, -sin_angle, 0],
                                    [sin_angle, cos_angle, 0],
                                    [0, 0, 1]])
    else:
        raise ValueError("Axis must be 0, 1, or 2.")
    return np.dot(rotation_matrix, v)


def eulerAnglesToRotationMatrix(theta):
    R_x = np.array([[1, 0, 0],
                    [0, cos(theta[0]), -sin(theta[0])],
                    [0, sin(theta[0]), cos(theta[0])]
                    ])

    R_y = np.array([[cos(theta[1]), 0, sin(theta[1])],
                    [0, 1, 0],
                    [-sin(theta[1]), 0, cos(theta[1])]
                    ])

    R_z = np.array([[cos(theta[2]), -sin(theta[2]), 0],
                    [sin(theta[2]), cos(theta[2]), 0],
                    [0, 0, 1]
                    ])

    R = np.dot(R_z, np.dot(R_y, R_x))

    return R

def isRotationMatrix(R) :
    Rt = np.transpose(R)
    shouldBeIdentity = np.dot(Rt, R)
    I = np.identity(3, dtype = R.dtype)
    n = np.linalg.norm(I - shouldBeIdentity)
    return n < 1e-6

def rotationMatrixToEulerAngles(R):
    assert (isRotationMatrix(R))

    sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])

    singular = sy < 1e-6

    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0

    return np.array([x, y, z])


def calc_camera_matrices(cam_data, no_distortion):
    """
    Generate the camera intrinsic matrix (mtx), the extrinsic info (rvec, tvec), and the distortion coefficients
    (distCoeffs) from the camera calibration info.
    """
    fx = cam_data["HorizontalFocalLength"]
    fy = cam_data["VerticalFocalLength"]
    cx = cam_data["LensCenterX"]
    cy = cam_data["LensCenterY"]
    k1 = cam_data["k1"]
    k2 = cam_data["k2"]
    p1 = cam_data["TangentialX"]
    p2 = cam_data["TangentialY"]
    k3 = cam_data["k3"]

    mtx = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    distCoeffs = np.array([k1, k2, p1, p2, k3]) if not no_distortion else None

    # Orientation and position of the camera
    orient_matrix = np.array(cam_data["OrientMatrix"]).reshape(3, 3)
    cam_pos = np.array([cam_data["posX"], cam_data["posY"], cam_data["posZ"]])


    assert np.allclose(orient_matrix.T @ orient_matrix, np.eye(3)), "Orientation matrix is not orthogonal"
    assert np.allclose(cv2.Rodrigues(cv2.Rodrigues(orient_matrix)[0])[0], orient_matrix), "Could not recover original matrix from rodrigues conversions"

    # Optitrack calibration parameters use different axes than our real world coordinates.
    # We have to perform rotations of the matrix with left and right multiplications (operate on rows and on columns)
    correct_axes_left = eulerAnglesToRotationMatrix([0.0, np.pi, np.pi])
    correct_axes_right = eulerAnglesToRotationMatrix([np.pi / 2, 0.0, np.pi])
    R = orient_matrix.T
    R = correct_axes_left @ R @ correct_axes_right
    #R = R / abs(np.linalg.det(R))
    assert np.allclose(R.T @ R, np.eye(3)), "R is not orthogonal"

    rvec = cv2.Rodrigues(R)[0]
    # Rodrigues conversion in OpenCV is very sensitive to the precision of the matrix.
    assert np.allclose(cv2.Rodrigues(rvec)[0], R), f"Could not recover R matrix from rodrigues operations: {R} vs {cv2.Rodrigues(rvec)[0]}"

    # The camera position is given in the Optitrack coordinate system, which is different from the one we use.
    # We apply axes correction from the right to obtain the position of the camera in our real world coordinates.
    cam_pos = cam_pos @ correct_axes_right
    # Convert camera position to OpenCV's translation vector
    tvec = -1 * R @ cam_pos.reshape(3, 1)
    #tvec[0] = -tvec[0]

    # Ensure the camera position is correct
    P_matrix, camera_position_3d = get_P_and_camera_pos(mtx, rvec, tvec)
    assert np.allclose(camera_position_3d,
                       cam_pos.reshape(3, 1)), f"Camera position does not match the expected position {cam_pos} vs {camera_position_3d}"

    if False and cam_data['serial_number'] <= 11785:
        # Print the vanish points
        print(f"Camera {cam_data['serial_number']}.")

        if cam_data['serial_number'] == 11782:
            exp_vanish_X = np.array([1006.01229881, - 91.64510242])
            exp_vanish_Y = np.array([-69947.21814414, - 1825.04525316])
            exp_vanish_Z = np.array([900.25014732, 3114.19781839])
            exp_world_zero = np.array([687.0, 782.0])
            exp_drone_pos = np.array([758, 474])
        elif cam_data['serial_number'] == 11785:
            exp_vanish_X = np.array([-12491.10226666, - 324.06283552])
            exp_vanish_Y = np.array([1137.33346316, - 204.35481251])
            exp_vanish_Z = np.array([954.66086021, 2638.06736629])
            exp_world_zero = np.array([1150.42842702,  675.82012687])
            exp_drone_pos = np.array([1047, 395])
        else:
            assert False, "Camera serial number not recognized"


        print("Vanish points:")
        x_vanish_point = cv2.projectPoints(np.atleast_2d(np.array([1.0, 0, 0])), rvec, np.zeros(3), mtx, distCoeffs)[0]
        y_vanish_point = cv2.projectPoints(np.atleast_2d(np.array([0.0, 1, 0])), rvec, np.zeros(3), mtx, distCoeffs)[0]
        z_vanish_point = cv2.projectPoints(np.atleast_2d(np.array([0.0, 0, 1])), rvec, np.zeros(3), mtx, distCoeffs)[0]
        x_error = np.linalg.norm(x_vanish_point.flatten() - exp_vanish_X)
        y_error = np.linalg.norm(y_vanish_point.flatten() - exp_vanish_Y)
        z_error = np.linalg.norm(z_vanish_point.flatten() - exp_vanish_Z)
        x_vanish_ok = "OK" if x_error < 5 else "FAIL"
        y_vanish_ok = "OK" if y_error < 5 else "FAIL"
        z_vanish_ok = "OK" if z_error < 5 else "FAIL"
        print(f"X: {x_vanish_point.flatten()}  {x_vanish_ok}  err: {x_error}")
        print(f"Y: {y_vanish_point.flatten()}  {y_vanish_ok}  err: {y_error}")
        print(f"Z: {z_vanish_point.flatten()}  {z_vanish_ok}  err: {z_error}")

        # Print the camera position and world (0,0,0) in the image coordinates
        world_zero = cv2.projectPoints(np.atleast_2d(np.array([0.0, 0.0, 0.0])), rvec, tvec, mtx, distCoeffs)[0]
        world_zero_error = np.linalg.norm(world_zero.flatten() - exp_world_zero)
        world_zero_ok = "OK" if world_zero_error < 5 else "FAIL"
        print(f"World (0,0,0) in image coordinates: {world_zero.flatten()}  {world_zero_ok}  err: {world_zero_error}")
        print(f" - (1,0,0) in image coordinates: {cv2.projectPoints(np.atleast_2d(np.array([1.0, 0.0, 0.0])), rvec, tvec, mtx, distCoeffs)[0].flatten()}")
        print(f" - (0,1,0) in image coordinates: {cv2.projectPoints(np.atleast_2d(np.array([0.0, 1.0, 0.0])), rvec, tvec, mtx, distCoeffs)[0].flatten()}")
        print(f" - (0,0,1) in image coordinates: {cv2.projectPoints(np.atleast_2d(np.array([0.0, 0.0, 1.0])), rvec, tvec, mtx, distCoeffs)[0].flatten()}")
        drone_pos = cv2.projectPoints(np.atleast_2d(np.array([0.33764378, -0.17361885, 0.75887054])), rvec, tvec, mtx, distCoeffs)[0].flatten()
        drone_pos_error = np.linalg.norm(drone_pos.flatten() - exp_drone_pos)
        drone_pos_ok = "OK" if drone_pos_error < 50 else "FAIL"
        print(f" - drone in image: {drone_pos}  {drone_pos_ok}  err: {drone_pos_error}")

        sum_err = x_error + y_error + z_error + world_zero_error + drone_pos_error
        best_left_rot = None
        best_right_rot = None
        best_rvec = rvec
        best_tvec = tvec
        # Test all the possible rotations of axes with the rotation matrix and check the vanish points
        for left_xrot, left_yrot, left_zrot, right_xrot, right_yrot, right_zrot in itertools.product([0.0, np.pi/2, np.pi, -np.pi/2], repeat=6):
            left_rot = eulerAnglesToRotationMatrix(np.array([left_xrot, left_yrot, left_zrot]))
            right_rot = eulerAnglesToRotationMatrix(np.array([right_xrot, right_yrot, right_zrot]))
            R = orient_matrix.T
            #R_euler = rotationMatrixToEulerAngles(R)
            #R = eulerAnglesToRotationMatrix(R_euler)
            R = left_rot @ R @ right_rot
            #R = R / abs(np.linalg.det(R))
            assert np.allclose(R.T @ R, np.eye(3)), "R is not orthogonal"
            rvec = cv2.Rodrigues(R)[0]
            # Rodrigues conversion in OpenCV is very sensitive to the precision of the matrix.
            assert np.allclose(cv2.Rodrigues(rvec)[0],
                               R), f"Could not recover R matrix from rodrigues operations: {R} vs {cv2.Rodrigues(rvec)[0]}"

            # cam_pos = eulerAnglesToRotationMatrix([np.pi/2, 0, np.pi]) @ np.array([[cam_data["posX"], cam_data["posY"], cam_data["posZ"]]]).reshape(3, 1)
            cam_pos = np.array([[cam_data["posX"], cam_data["posY"], cam_data["posZ"]]]) @ correct_axes_right
            # Convert camera position to OpenCV's translation vector
            tvec = -1 * R @ cam_pos.reshape(3, 1)

            x_vanish_point = cv2.projectPoints(np.atleast_2d(np.array([1.0, 0, 0])), rvec, np.zeros(3), mtx, distCoeffs)[0]
            y_vanish_point = cv2.projectPoints(np.atleast_2d(np.array([0.0, 1, 0])), rvec, np.zeros(3), mtx, distCoeffs)[0]
            z_vanish_point = cv2.projectPoints(np.atleast_2d(np.array([0.0, 0, 1])), rvec, np.zeros(3), mtx, distCoeffs)[0]
            x_error = np.linalg.norm(x_vanish_point.flatten() - exp_vanish_X)
            y_error = np.linalg.norm(y_vanish_point.flatten() - exp_vanish_Y)
            z_error = np.linalg.norm(z_vanish_point.flatten() - exp_vanish_Z)
            world_zero = cv2.projectPoints(np.atleast_2d(np.array([0.0, 0.0, 0.0])), rvec, tvec, mtx, distCoeffs)[0]
            world_zero_error = np.linalg.norm(world_zero.flatten() - exp_world_zero)
            drone_pos = cv2.projectPoints(np.atleast_2d(np.array([0.33764378, -0.17361885, 0.75887054])), rvec, tvec, mtx, distCoeffs)[0].flatten()
            drone_pos_error = np.linalg.norm(drone_pos.flatten() - exp_drone_pos)

            if x_error + y_error + z_error + world_zero_error + drone_pos_error < sum_err:
                sum_err = x_error + y_error + z_error + world_zero_error + drone_pos_error
                best_rvec = rvec
                best_tvec = tvec
                print(f"Found better rotation: {left_xrot}, {left_yrot}, {left_zrot} | {right_xrot}, {right_yrot}, {right_zrot} with error {sum_err}")
                print(f"X: {x_vanish_point.flatten()}  err: {x_error}")
                print(f"Y: {y_vanish_point.flatten()}  err: {y_error}")
                print(f"Z: {z_vanish_point.flatten()}  err: {z_error}")
                print(f"world_zero in image: {world_zero.flatten()}  err: {world_zero_error}")
                print(f"drone in image: {drone_pos}  err: {drone_pos_error}")

        print()

        rvec = best_rvec
        tvec = best_tvec

    return mtx, rvec, tvec, distCoeffs

def get_P_and_camera_pos(mtx, rvec, tvec):
    R = cv2.Rodrigues(rvec)[0]
    t = tvec.reshape(3, 1)
    Rt = np.concatenate([R, t], axis=-1)  # [R|t]
    P = np.matmul(mtx, Rt)  # K[R|t]
    camera_position_3d = -np.matmul(R.T, t)  # -R^T * t
    return P, camera_position_3d


class CameraInfo:
    def __init__(self, cam_data, no_distortion):
        self.cam_data = cam_data
        self.id_in_capture = cam_data["id"]
        self.serial_number = cam_data["serial_number"]
        self.is_color = cam_data["is_color"]
        self.image_width = cam_data["resx"]
        self.image_height = cam_data["resy"]
        self.mtx, self.rvec, self.tvec, self.distCoeffs = calc_camera_matrices(cam_data, no_distortion)
        self.P, self.position = get_P_and_camera_pos(self.mtx, self.rvec, self.tvec)


def parse_calibration(json_file, no_distortion) -> List[CameraInfo]:
    with open(json_file, "r") as f:
        data = json.load(f)

    # Navigate to the cameras list
    cameras = data.get("allfile", {}).get("cameras", {}).get("impl", [])
    out_cameras = []

    def extract_value(item):
        """
        If the item is a dict (for example: {"U32": 8} or {"Double": 0.5}), extract the numeric value.
        Otherwise, return the item as-is.
        """
        if isinstance(item, dict):
            # If there's exactly one key, return its value.
            if len(item) == 1:
                return list(item.values())[0]
        return item

    for camera in cameras:
        # Skip if the camera entry is empty
        if not camera or "data" not in camera:
            continue
        cam_data = camera["data"]
        extracted_cam_data = {}
        for key, val in cam_data.items():
            value = extract_value(cam_data[key])
            extracted_cam_data[key] = value
        camera_info = CameraInfo(extracted_cam_data, no_distortion)
        out_cameras.append(camera_info)

    return out_cameras


def generate_camera_json(camera_info: CameraInfo, output_file):
    """
    Generate a JSON file with the specified structure from the camera information.

    camera_info: CameraInfo object containing camera data.
    output_file: Path to the output JSON file.
    """

    position = camera_info.position.flatten().tolist()
    rvec = camera_info.rvec.flatten().tolist()
    tvec = camera_info.tvec.flatten().tolist()

    if camera_info.distCoeffs is None:
        distortion = False
        dist_coeffs = []
    else:
        distortion = bool(camera_info.distCoeffs.any())
        dist_coeffs = camera_info.distCoeffs.flatten().tolist()

    camera_data = {
        "IP": "",
        "name": str(camera_info.serial_number),
        "position": position,
        "image": {
            "width": camera_info.image_width,
            "height": camera_info.image_height
        },
        "calibration": {
            "distortion": distortion,
            "map_coord_direction": "right-handed",
            "intr_mtx": camera_info.mtx.tolist(),
            "dist_coeffs": dist_coeffs,
            "rvec": rvec,
            "tvec": tvec
        }
    }

    with open(output_file, 'w') as f:
        json.dump(camera_data, f, indent=4)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("calibration_file", type=str, help="Path to the calibration file")
    parser.add_argument("--out_dir", type=str, default=".", help="Output directory for JSON files")
    parser.add_argument("--only_color", action="store_true", help="Only process color cameras")
    parser.add_argument("--no_distortion", action="store_true", help="Ignore distortion coefficients")
    args = parser.parse_args()

    cameras_info = parse_calibration(args.calibration_file, args.no_distortion)
    print(f"Found {len(cameras_info)} cameras in the calibration file.")

    # Generate a JSON file for each camera
    for camera in cameras_info:
        if args.only_color and not camera.is_color:
            continue
        output_file_name = f"Node{camera.serial_number}.json"
        output_file = f"{args.out_dir}/{output_file_name}"
        generate_camera_json(camera, output_file)
        print(f"Generated JSON for camera {camera.serial_number} at {output_file}")

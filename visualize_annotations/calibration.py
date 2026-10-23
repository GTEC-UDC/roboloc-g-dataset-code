import cv2
import numpy as np

def opencv_distort_point(point, mtx, dist, normalized_input=False, normalized_output=False):
    """ Distorts a 2D point using the given distortion coefficients.
        point: the 2D point to be distorted
        mtx: the camera projection matrix
        dist: the distortion coefficients
    """
    x, y = point
    k1, k2, p1, p2, k3 = dist[0:5]
    if len(dist) > 5:
        k4, k5, k6 = dist[5:8]
    else:
        k4, k5, k6 = [0] * 3

    if normalized_input:
        xn = x
        yn = y
    else:
        # Obtain the normalized coordinates
        xn = (x - mtx[0][2]) / mtx[0][0]
        yn = (y - mtx[1][2]) / mtx[1][1]

    # Apply distortion
    r2 = xn ** 2 + yn ** 2
    k_factor = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
    xd = xn * k_factor + 2 * p1 * xn * yn + p2 * (r2 + 2 * xn ** 2)
    yd = yn * k_factor + 2 * p2 * xn * yn + p1 * (r2 + 2 * yn ** 2)

    if not normalized_output:
        # Obtain the distorted coordinates
        xd = xd * mtx[0][0] + mtx[0][2]
        yd = yd * mtx[1][1] + mtx[1][2]

    return np.array([xd, yd])


def opencv_distort_points(points, mtx, dist, normalized_input=False, normalized_output=False, limit_distortion=False):
    """ Distorts a set of 2D points using the given distortion coefficients.
        points: the 2D points to be distorted
        mtx: the camera projection matrix
        dist: the distortion coefficients
    """
    if points.ndim == 1:
        return opencv_distort_point(points, mtx, dist, normalized_input, normalized_output)
    distorted_points = []
    for point in points:
        distorted_point = opencv_distort_point(point, mtx, dist, normalized_input=normalized_input,
                                               normalized_output=normalized_output)
        distorted_points.append(distorted_point)

    return np.array(distorted_points)

def opencv_check_distortion(mtx, dist, img_size, print_info=False, rms_threshold=None):
    """ Checks if the given distortion coefficients are correct by checking the distortion on image bounds.
        mtx: the camera projection matrix
        dist: the distortion coefficients
        img_size: the dimensions of the image (width, height)
        print_info: whether to print debug the information
        rms_threshold: the threshold for the maximum RMS error. If None, the threshold is set to norm(img_size)/32
    """
    rms_threshold = np.linalg.norm(img_size) / 32 if rms_threshold is None else rms_threshold
    # Points to check
    points_norm = np.array([
        (-1, -1), (-1, 1), (1, 1), (1, -1),  # Corners
        (-1, 0), (1, 0),  # Horizontal center
        (0, -1), (0, 1),  # Vertical center
        (0, 0)  # Center
        #(-1, 1.2), (0, 1.2), (1, 1.2)
    ])
    img_size = np.array(img_size)
    points_orig = points_norm * (img_size / 2) + img_size / 2
    center = img_size / 2
    center = cv2.undistortPoints(np.expand_dims(center, axis=0), mtx, dist, R=mtx).squeeze()
    center_d = opencv_distort_point(center, mtx, dist)

    #print_info and print(f'points_orig:\n{points_orig}')
    points_undist = cv2.undistortPoints(points_orig, mtx, dist, R=mtx).squeeze()
    #print_info and print(f'points undistorted:\n{points_undist}')
    reproj_points = [opencv_distort_point(p, mtx, dist) for p in points_undist]
    #print_info and print(f'points redistorted:\n{reproj_points}')
    reproj_error = np.linalg.norm(np.array(reproj_points) - points_orig, axis=1)
    rms_error = np.sqrt(np.mean(reproj_error ** 2))
    max_rms_error = np.max(reproj_error)
    print_info and print(f'RMS error: {rms_error}. Max RMS error: {max_rms_error}')
    if max_rms_error > rms_threshold:
        return False

    k1, k2, p1, p2, k3 = dist[0:5]
    r2 = (mtx[0][2] / mtx[0][0]) ** 2 + (mtx[1][2] / mtx[1][1]) ** 2
    if 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3 < 0:
        return False

    #return True

    for point in points_undist:
        # generate several points from the center to the point and check that the distorted coordinates have the correct
        # distance to the center
        previous_distance = 0.0
        for dist_fact in np.linspace(-0.5, 0.0, 6):
            p = point + dist_fact * (point - center)
            p_d = opencv_distort_point(p, mtx, dist)
            d = np.linalg.norm(center_d - np.array(p_d))
            if d < previous_distance:
                #print_info and print(f'Point {p} is closer to the center ({center}) than the previous point ({p_d})')
                return False
            previous_distance = d
    #print_info and print('Distortion is correct')
    return True

def opencv_project_point_safe(point_3d, rvec, tvec, cameraMatrix, distCoeffs):
    """ Projects a 3D point using the given camera parameters.
        point_3d: the 3D point to be projected
        rvec: the rotation vector
        tvec: the translation vector
        cameraMatrix: the camera matrix
        distCoeffs: the distortion coefficients
    """
    return opencv_project_points_safe(np.atleast_2d(point_3d), rvec, tvec, cameraMatrix, distCoeffs).squeeze()

def opencv_project_points_safe(points_3d, rvec, tvec, cameraMatrix, distCoeffs):
    """ Projects a set of 3D points using the given camera parameters.
        points_3d: the 3D points to be projected
        rvec: the rotation vector
        tvec: the translation vector
        cameraMatrix: the camera matrix
        distCoeffs: the distortion coefficients
    """
    points_3d = np.array(points_3d)
    imgpts_nodist, _ = cv2.projectPoints(points_3d, rvec, tvec, cameraMatrix, None)
    imgpts_nodist = imgpts_nodist.reshape(-1, 2)
    imgpts, _ = cv2.projectPoints(points_3d, rvec, tvec, cameraMatrix, distCoeffs)
    imgpts = imgpts.reshape(-1, 2)
    # Limit the distortion of the image bounds
    x_size = cameraMatrix[0, 2] * 2
    y_size = cameraMatrix[1, 2] * 2
    x_margin = x_size / 10
    y_margin = y_size / 10
    mask = np.logical_or(np.logical_or(imgpts_nodist[:, 0] < -x_margin, imgpts_nodist[:, 0] > x_size+x_margin),
                         np.logical_or(imgpts_nodist[:, 1] < -y_margin, imgpts_nodist[:, 1] > y_size+y_margin))
    # Also limit the distortion distance
    mask = np.logical_or(mask, np.linalg.norm(imgpts_nodist - imgpts, axis=1) > np.sqrt(x_size ** 2 + y_size ** 2) / 4)

    imgpts[mask] = imgpts_nodist[mask]

    return imgpts



def opencv_estimate_intrinsic_matrix(objpoints, imgpoints, img_size, estimate_distortion=False, fisheye_model=False,
                                     initial_intrinsic_matrix=None, initial_distortion_coefs=None, calib_flags=0,
                                     symmetric=True):
    """ Estimates the intrinsic matrix and the distortion parameters.
        objpoints: list of 3D points in real world coordinates
        imgpoints: list of corresponding 2D points in image coordinates
        img_size: the dimensions of the image (width, height)
        estimate_distortion: if True, the distortion coefficients will be estimated
        fisheye_model: if True, the fisheye model will be used
    """
    objpoints = np.array(objpoints, dtype=np.float32)
    imgpoints = np.array(imgpoints, dtype=np.float32)

    # Generate a list of matrices with planar points
    objpoints_planar = []
    imgpoints_planar = []
    for axis in [0, 1, 2]:
        axis_unique = np.unique(objpoints[:, axis])
        for num in axis_unique:
            if sum(objpoints[:, axis] == num) < 6:
                continue
            # Select the points that belong to the current plane
            objpoints_plane = objpoints[objpoints[:, axis] == num].copy()
            # Swap the column axis to the last one
            objpoints_plane = objpoints_plane[:, [(axis + 1) % 3, (axis + 2) % 3, axis]]
            objpoints_plane[:, 2] = 0
            if np.unique(objpoints_plane[:, 0]).size == 1 or np.unique(objpoints_plane[:, 1]).size == 1:
                # Discard when only a line is defined
                continue
            imgpoints_plane = imgpoints[objpoints[:, axis] == num].copy()
            objpoints_planar.append(objpoints_plane)
            imgpoints_planar.append(imgpoints_plane)

            if symmetric:
                # Assume the camera distortion is symmetric. Generate mirror points and append them to the list
                def horiz_mirror_img_point(img_point):
                    return (img_size[0] - img_point[0], img_point[1])

                def vert_mirror_img_point(img_point):
                    return (img_point[0], img_size[1] - img_point[1])

                objpoints_planar.append(objpoints_plane)
                imgpoints_planar.append(
                    np.array([horiz_mirror_img_point(img_point) for img_point in imgpoints_plane], dtype=np.float32))
                objpoints_planar.append(objpoints_plane)
                imgpoints_planar.append(
                    np.array([vert_mirror_img_point(img_point) for img_point in imgpoints_plane], dtype=np.float32))

    flags = calib_flags
    calibrate = cv2.calibrateCamera
    if not estimate_distortion:
        flags_zero_distortion = cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_K4 | \
                                cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6 | cv2.CALIB_ZERO_TANGENT_DIST  # | cv2.CALIB_FIX_PRINCIPAL_POINT
        flags |= flags_zero_distortion
        calibrate = opencv_safe_dist_calibration
    if fisheye_model:
        calibrate = cv2.fisheye.calibrate
        # fixme: bug in opencv fisheye.calibrate.

    # term_crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, np.finfo(float).eps)

    try:
        ret, mtx, dist, rvecs, tvecs = calibrate(objpoints_planar, imgpoints_planar, tuple(img_size),
                                                 initial_intrinsic_matrix, initial_distortion_coefs,
                                                 flags=flags)
    except:
        return np.inf, None, None

    return ret, mtx, dist


def opencv_intrinsic_matrix_from_fov(fov_x, fov_y, img_size, focal_length=1.0, fov_unit='deg'):
    """ Returns the intrinsic matrix based on the field of view.
        fov_x: the horizontal field of view
        fov_y: the vertical field of view
        img_size: the dimensions of the image (width, height)
        fov_unit: the unit of the field of view (deg, rad, m)
        fov_scale: the scale of the field of view
    """
    if fov_unit == 'deg':
        fov_x = np.deg2rad(fov_x)
        fov_y = np.deg2rad(fov_y)
    elif fov_unit == 'rad':
        pass
    else:
        raise ValueError('Unknown fov_unit: {}'.format(fov_unit))

    fx = focal_length * img_size[0] / (2 * np.tan(fov_x / 2))
    fy = focal_length * img_size[1] / (2 * np.tan(fov_y / 2))
    cx = img_size[0] / 2
    cy = img_size[1] / 2

    mtx = np.array([[fx, 0, cx],
                    [0, fy, cy],
                    [0, 0, 1]], dtype=np.float32)

    return mtx

def get_camera_fov(mtx, img_size, fov_unit='deg'):
    """ Returns the field of view of the camera based on the intrinsic matrix.
        mtx: the intrinsic matrix
        img_size: the dimensions of the image (width, height)
    """
    fx = mtx[0, 0]
    fy = mtx[1, 1]
    cx = mtx[0, 2]
    cy = mtx[1, 2]

    fov_x = 2 * np.arctan(img_size[0] / (2 * fx))
    fov_y = 2 * np.arctan(img_size[1] / (2 * fy))

    if fov_unit == 'deg':
        fov_x = np.rad2deg(fov_x)
        fov_y = np.rad2deg(fov_y)
    elif fov_unit == 'rad':
        pass
    else:
        raise ValueError('Unknown fov_unit: {}'.format(fov_unit))

    return fov_x, fov_y

def opencv_safe_dist_calibration(objpoints, imgpoints, img_size, intrinsic_matrix=None, distortion_coefs=None, flags=0,
                                 max_iter=40, avoid_unreal_distortion=True):
    """
    Wraps opencv's calibrateCamera function to avoid incorrect distortion estimation when the number of points is too low.
    The k1, k2, k3 should have the same sign.
    """

    mtx = intrinsic_matrix
    dist = distortion_coefs
    best_results = (np.inf, mtx, dist, None, None)

    term_criteria_one_iter = (cv2.TERM_CRITERIA_MAX_ITER, 1, 1.0)
    iter_flags = 0

    for i in range(max_iter):
        last_mtx = mtx.copy() if mtx is not None else None
        last_dist = dist.copy() if dist is not None else None
        if last_mtx is not None:
            iter_flags |= cv2.CALIB_USE_INTRINSIC_GUESS

            if last_mtx[0, 2] < 0 or last_mtx[0, 2] >= img_size[0] or \
                    last_mtx[1, 2] < 0 or last_mtx[1, 2] >= img_size[1]:
                # The principal point is outside the image.
                # This is likely to happen when the principal point is not in the center of the image.
                # In this case, we will try to fix the principal point by moving it to the center of the image.
                # This is not a good solution, but it is better than doing nothing.
                last_mtx[0, 2] = img_size[0] / 2
                last_mtx[1, 2] = img_size[1] / 2

            if last_mtx[0, 0] <= 0 or last_mtx[1, 1] <= 0:
                # The focal length is not positive.
                last_mtx = intrinsic_matrix.copy() if intrinsic_matrix is not None else None

        if last_mtx is not None and np.isnan(last_mtx).any():
            # The intrinsic matrix has NaN.
            last_mtx = intrinsic_matrix.copy() if intrinsic_matrix is not None else None
        if last_dist is not None and np.isnan(last_dist).any():
            # The distortion coefficients has NaN.
            last_dist[np.isnan(last_dist)] = 0

        rms, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, tuple(img_size),
                                                           last_mtx, last_dist, flags=flags | iter_flags,
                                                           criteria=term_criteria_one_iter)
        iter_flags = 0
        # check correct dist vector.
        # The distortion vector has the values k1,k2,p1,p2 and k3. All the k values should have the same sign.
        dist = dist.flatten()
        if avoid_unreal_distortion and not (np.all(np.sign(dist)[[0, 1, 4]] >= 0) or np.all(np.sign(dist)[[0, 1, 4]] <= 0)):
            # Correct the distortion vector. The k1, k2, k3 should have the same sign. Find the index with the wrong sign.
            pos = np.sign(dist) > 0
            pos[[2, 3]] = False
            neg = np.sign(dist) < 0
            neg[[2, 3]] = False
            if sum(pos) > sum(neg):
                mask = neg
            else:
                mask = pos
            dist[mask] = 0

            if mask[0]:
                iter_flags |= cv2.CALIB_FIX_K1
            if mask[1]:
                iter_flags |= cv2.CALIB_FIX_K2
            if mask[4]:
                iter_flags |= cv2.CALIB_FIX_K3

            continue

        invalid_result = False
        while not opencv_check_distortion(mtx, dist, img_size):
            invalid_result = True
            # The distortion is too large.
            # Try to fix it by increasing the focal length.
            #mtx[0, 0] *= 1.1
            #mtx[1, 1] *= 1.1
            # Reduce the distortion vector.
            dist = dist * 0.9

        if invalid_result:
            continue

        if rms < best_results[0]:
            best_results = (rms, mtx.copy(), dist.copy(), rvecs.copy(), tvecs.copy())

    return best_results


def opencv_fisheye_calibration(objpoints, imgpoints, img_size, flags=0, max_iter=30):
    """
    Calibration using opencv's fisheye module.
    """

    # flags |= cv2.fisheye.CALIB_FIX_K2 | cv2.fisheye.CALIB_FIX_K3 | cv2.fisheye.CALIB_FIX_K4
    # flags |= cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND

    mtx = None
    dist = None
    best_results = (np.inf, mtx, dist, None, None)
    best_params = None
    term_criteria_one_iter = (cv2.TERM_CRITERIA_MAX_ITER, 1, 1.0)

    for fov_x in range(100, 160, 5):
        for fov_y in range(100, 160, 5):
            for focal_length in np.linspace(0.5, 3, 6):
                mtx_fov = opencv_intrinsic_matrix_from_fov(fov_x, fov_y, img_size, focal_length=focal_length)
                mtx = mtx_fov.copy()
                dist = None
                iter_flags = 0
                for iter in range(max_iter):
                    last_mtx = mtx.copy() if mtx is not None else None
                    last_dist = dist.copy() if dist is not None else None
                    if last_mtx is not None:
                        iter_flags |= cv2.fisheye.CALIB_USE_INTRINSIC_GUESS
                        last_dist = np.zeros(4) if last_dist is None else last_dist.copy()

                        if last_mtx[0, 2] < 0 or last_mtx[0, 2] >= img_size[0] or \
                                last_mtx[1, 2] < 0 or last_mtx[1, 2] >= img_size[1]:
                            # The principal point is outside the image.
                            last_mtx[0, 2] = img_size[0] / 2
                            last_mtx[1, 2] = img_size[1] / 2

                        if last_mtx[0, 0] <= 0 or last_mtx[1, 1] <= 0:
                            # The focal length is not positive.
                            last_mtx = mtx_fov.copy()

                        if last_mtx[0, 1] < 0:
                            last_mtx[0, 1] = 0

                    try:
                        rms, mtx, dist, rvecs, tvecs = cv2.fisheye.calibrate([np.float32(objpoints)],
                                                                             [np.float32(imgpoints)],
                                                                             tuple(img_size),
                                                                             last_mtx, last_dist,
                                                                             flags=flags | iter_flags,
                                                                             criteria=term_criteria_one_iter)
                    except Exception as inst:
                        break

                    iter_flags = 0

                    # check correct dist vector. All the distortion values should have the same sign.
                    invalid_result = False
                    dist = dist.flatten()
                    """if not (np.all(np.sign(dist) >= 0) or np.all(np.sign(dist) <= 0)):
                        invalid_result = True
                        dist = np.zeros(4)
                        pos = np.sign(dist) > 0
                        neg = np.sign(dist) < 0
                        if sum(pos) > sum(neg):
                            mask = neg
                        else:
                            mask = pos
                        dist[mask] = 0
                        if mask[0]:
                            iter_flags |= cv2.CALIB_FIX_K1
                        if mask[1]:
                            iter_flags |= cv2.CALIB_FIX_K2
                        if mask[2]:
                            iter_flags |= cv2.CALIB_FIX_K3
                        if mask[3]:
                            iter_flags |= cv2.CALIB_FIX_K4"""

                    # They also should be bounded by -5 and 5.
                    if np.any(np.abs(dist) > 5):
                        invalid_result = True
                        dist = np.clip(dist, -5, 5)

                    if invalid_result:
                        continue

                    if rms < best_results[0]:
                        best_results = (rms, mtx.copy(), dist.copy(), rvecs.copy(), tvecs.copy())
                        best_params = (fov_x, fov_y, focal_length)

    print(
        f"opencv_fisheye_calibration(): FOV={best_params[0]}x{best_params[1]}, Focal Length={best_params[2]}, RMS={best_results[0]}, DIST={best_results[2]}")

    return best_results


def get_P_and_camera_pos(mtx, rvecs, tvecs):
    R = cv2.Rodrigues(rvecs[0])[0]
    t = tvecs[0]
    Rt = np.concatenate([R, t.reshape(3,1)], axis=-1)  # [R|t]
    P = np.matmul(mtx, Rt)  # K[R|t]
    camera_position_3d = -np.matmul(R.T, t)  # -R^T * t
    return P, camera_position_3d

def opencv_calibration(objpoints, imgpoints, img_size, estimate_distortion=False, fisheye_model=False,
                       intr_mtx=None, dist_coeffs=None, flags=0, safe_distortion=True):
    """ Returns the camera projection matrix for the given real world 3d positions and image coordinates.
        The camera projection matrix is the 3x4 matrix that can be applied to a 3D point to obtain the corresponding 2D point.
        objpoints: list of 3D points in real world coordinates
        imgpoints: list of corresponding 2D points in image coordinates
        img_size: the dimensions of the image (width, height)
    """

    objpoints = np.array(objpoints, dtype=np.float32)
    imgpoints = np.array(imgpoints, dtype=np.float32)

    if not estimate_distortion:
        flags_zero_distortion = cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_K4 | \
                                cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6 | cv2.CALIB_ZERO_TANGENT_DIST  # | cv2.CALIB_FIX_PRINCIPAL_POINT
        flags |= flags_zero_distortion

    if fisheye_model:
        # Initial mtx and dist estimation
        if intr_mtx is not None:
            # Already provided
            mtx = intr_mtx.copy()
            dist = dist_coeffs.copy() if dist_coeffs is not None else np.zeros(4, dtype=intr_mtx.dtype)
        else:
            rms_est_safe, mtx, dist, rvecs, tvecs = opencv_fisheye_calibration([objpoints], [imgpoints], img_size, flags=flags)

        rms_est_safe, mtx, dist, rvecs, tvecs = cv2.fisheye.calibrate([np.float32([objpoints])],
                                                             [np.float32([imgpoints])],
                                                             tuple(img_size),
                                                             mtx, dist,
                                                             flags=flags | cv2.fisheye.CALIB_USE_INTRINSIC_GUESS)
        P, camera_position_3d = get_P_and_camera_pos(mtx, rvecs, tvecs)
        return P, mtx, dist, rvecs, tvecs, camera_position_3d, rms_est_safe

    if intr_mtx is not None:
        mtx = np.array(intr_mtx)
        dist = np.array(dist_coeffs) if dist_coeffs is not None else None
        if not estimate_distortion or dist is not None:
            # Use solvePnP to obtain the extrinsic parameters
            ret, rvec, tvec = cv2.solvePnP(objpoints, imgpoints, mtx, dist, flags=cv2.SOLVEPNP_ITERATIVE)
            rvecs = [rvec]
            tvecs = [tvec]
            P, camera_position_3d = get_P_and_camera_pos(mtx, rvecs, tvecs)
            return P, mtx, dist, rvecs, tvecs, camera_position_3d, np.nan
    else:
        # Obtain a first guess for the camera projection matrix
        rms_est, mtx, dist = opencv_estimate_intrinsic_matrix(objpoints, imgpoints, img_size,
                                                              estimate_distortion, fisheye_model,
                                                              None, dist_coeffs, calib_flags=flags)

        if mtx is not None:
            rms_est_safe, mtx_, dist_, rvecs_, tvecs_ = opencv_safe_dist_calibration(
                [objpoints], [imgpoints], tuple(img_size), mtx, dist, flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)
        else:
            rms_est_safe = np.inf
            rms_est_unsafe = np.inf

        print('opencv_estimate_intrinsic_matrix. RMS={}. Safe RMS={}.'.format(rms_est, rms_est_safe))

        if not safe_distortion:
            rms_est_unsafe, mtx, dist, rvecs, tvecs = cv2.calibrateCamera([objpoints], [imgpoints], tuple(img_size),
                                                               mtx, dist, flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)
            P, camera_position_3d = get_P_and_camera_pos(mtx, rvecs, tvecs)
            print(f'safe_distortion==False: Using OpenCV estimate of intrinsic matrix. RMS: {rms_est_unsafe}')
            return P, mtx, dist, rvecs, tvecs, camera_position_3d, rms_est_unsafe


        # Checking the opencv_intrinsic_matrix_from_fov function
        dist_fov = np.zeros((5, 1), dtype=np.float32) if dist_coeffs is None else dist_coeffs

        # Dict to store the best results. Ordered by the RMS error.
        #best_params_dict = {1000: (np.array([]), 90.0, 60.0, 1.0, np.inf)}
        best_params_dict = {1000: (np.array([]), 90.0, 60.0, 1.0)}
        best_params_dict_size = 5  # only store the best 5 results

        def param_generator():
            for fov_x in range(20, 160, 5):
                for fov_y in range(20, 160, 5):
                    yield (fov_x, fov_y, 1.0)
                    #for focal_length in np.linspace(0.5, 3, 20):
                    #    yield (fov_x, fov_y, focal_length)

        def param_generator2():
            used_params = set()
            step = 40
            max_offset = 10
            while step > 1:
                step /= 2
                max_offset += 10
                for fov_x in np.arange(20, 120, step):
                    for offset in np.arange(0, max_offset+1, step):
                        if fov_x - offset <= 5 or fov_x + offset >= 175:
                            continue
                        for sign in [-1, 1]:
                            param = (fov_x, fov_x + sign*offset, 1.0)
                            if param not in used_params:
                                used_params.add(param)
                                yield param

        def param_generator_random():
            while True:
                fov_x = np.random.uniform(60, 150)
                fov_y = np.random.uniform(60, 150)
                focal_length = np.random.uniform(0.5, 4)
                yield (fov_x, fov_y, focal_length)

        min_iters = 30
        #max_iters = 2000
        max_iters = 1000
        param_gen = param_generator2()
        it = 0
        for fov_x, fov_y, focal_length in param_gen:
            it += 1
            if it > max_iters:
                break
            mtx_fov = opencv_intrinsic_matrix_from_fov(fov_x, fov_y, img_size, focal_length=focal_length)
            rms_fov, mtx_, dist_, rvecs_, tvecs_ = opencv_safe_dist_calibration([objpoints], [imgpoints],
                                                                                tuple(img_size), mtx_fov.copy(),
                                                                                dist_fov.copy(),
                                                                                flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)

            if rms_fov < max(best_params_dict.keys()):
                #best_params_dict[rms_fov] = (mtx_fov, fov_x, fov_y, focal_length, np.linalg.norm(dist_))
                best_params_dict[rms_fov] = (mtx_fov, fov_x, fov_y, focal_length)
                if len(best_params_dict) > best_params_dict_size:
                    best_params_dict.pop(max(best_params_dict.keys()))
                min_rms = min(best_params_dict.keys())
                max_rms = max(best_params_dict.keys())
                print('Iteration {}. Best RMS={}. Worst RMS={}.'.format(it, min_rms, max_rms))
                if min_rms + 0.3 > max_rms and it > min_iters and min_rms < 10:
                    break

        # Get the best result
        min_rms_fov = min(best_params_dict.keys())
        best_params_dict = {k: v for k, v in best_params_dict.items() if k <= min_rms_fov + 0.3}
        #max_rms_fov = max(best_params_dict.keys())
        mtx_fov, fov_x, fov_y, focal_length = best_params_dict[min_rms_fov]
        rms_fov = min_rms_fov
        # Select the result with the lowest distortion norm
        #mtx_fov, fov_x, fov_y, focal_length, dist_norm = min(best_params_dict.values(), key=lambda x: x[4])
        #rms_fov = {rms: value for rms, value in best_params_dict.items() if value[4] == dist_norm}
        #rms_fov = min(rms_fov.keys())
        #_, _, _, _, max_dist_norm = max(best_params_dict.values(), key=lambda x: x[4])

        fov_x_final, fov_y_final = get_camera_fov(mtx_fov, img_size, fov_unit='deg')
        print('opencv_intrinsic_matrix_from_fov with fov_x={}, fov_y={} and focal_length={}. '
              'Final RMS={}. Final fov_x={} and fov_y={}.'.format(
                fov_x, fov_y, focal_length, rms_fov, fov_x_final, fov_y_final))

        if rms_fov < rms_est_safe:
            print('Using opencv_intrinsic_matrix_from_fov initialization')
            mtx = mtx_fov
            dist = dist_fov
        else:
            print('Using opencv_estimate_intrinsic_matrix initialization')

    if safe_distortion:
        # Compute camera calibration matrix and distortion coefficients given object points and image points
        rms_est_safe, mtx, dist, rvecs, tvecs = opencv_safe_dist_calibration([objpoints], [imgpoints], tuple(img_size), mtx, dist,
                                                                    flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)
    else:
        print('safe_distortion==False')
        rms_est_safe, mtx, dist, rvecs, tvecs = cv2.calibrateCamera([objpoints], [imgpoints], tuple(img_size),
                                                           mtx, dist, flags=cv2.CALIB_USE_INTRINSIC_GUESS | flags)

    P, camera_position_3d = get_P_and_camera_pos(mtx, rvecs, tvecs)
    return P, mtx, dist, rvecs, tvecs, camera_position_3d, rms_est_safe


class OpenCVCalibration:
    """ Calibration using the already known intrinsic and extrinsic matrices and the distortion coefficients using the
     OpenCV format. """

    def __init__(self, img_dims, intr_mtx, rvecs, tvecs, dist_coeffs=None, cam_pos_3d=None):
        self.fisheye_model = False

        self.img_dims = img_dims

        self.mtx = intr_mtx
        self.dist = dist_coeffs
        self.rvecs = rvecs
        self.tvecs = tvecs
        R = cv2.Rodrigues(rvecs[0])[0]
        t = tvecs[0]
        self.Rt = np.concatenate([R, tvecs.reshape(3,1)], axis=-1)  # [R|t]
        self.P, self.cam_pos_3d_est = get_P_and_camera_pos(self.mtx, self.rvecs, self.tvecs)

        if cam_pos_3d is not None:
            if not np.allclose(self.cam_pos_3d_est, cam_pos_3d, atol=0.005):
                print(f'WARNING: Estimated camera position: {self.cam_pos_3d_est} vs {cam_pos_3d}')
            self.cam_pos_3d = np.array(cam_pos_3d).squeeze()
        else:
            self.cam_pos_3d = self.cam_pos_3d_est.squeeze()

        # TODO: ignore distortion to avoid problems
        self.z_vanish_point, _ = cv2.projectPoints(np.atleast_2d(np.array([0, 0, 1], dtype=np.float32)), rvecs[0],
                                                   np.zeros(3), self.mtx, self.dist)

        self.x_vanish_point, _ = cv2.projectPoints(np.atleast_2d(np.array([1, 0, 0], dtype=np.float32)), rvecs[0],
                                                   np.zeros(3), self.mtx, self.dist)

        self.y_vanish_point, _ = cv2.projectPoints(np.atleast_2d(np.array([0, 1, 0], dtype=np.float32)), rvecs[0],
                                                   np.zeros(3), self.mtx, self.dist)

        self.z_vanish_point = self.z_vanish_point.flatten()
        self.x_vanish_point = self.x_vanish_point.flatten()
        self.y_vanish_point = self.y_vanish_point.flatten()

        cam_direction_vec = (R.T @ (np.array([[0,0,1]]).T)).squeeze()
        self.pan_angle = np.arctan2(cam_direction_vec[1], cam_direction_vec[0])
        self.tilt_angle = np.arctan2(cam_direction_vec[2], np.linalg.norm(cam_direction_vec[:2]))
        #print(f"Pan angle: {self.pan_angle*180/np.pi}")
        #print(f"Tilt angle: {self.tilt_angle*180/np.pi}")
        self.calib_fov_x, self.calib_fov_y = get_camera_fov(self.mtx, self.img_dims, fov_unit='deg')

        # get max and minimum pan and tilt angles

        """img_pos_mesh = np.array([
            [0, 0], [self.img_dims[0], 0],  # top
            [self.img_dims[0], self.img_dims[1]], [0, self.img_dims[1]],  # bottom
            [0, img_dims[1] / 2], [img_dims[0], img_dims[1] / 2], # center horiz
            [img_dims[0] / 2, 0], [img_dims[0] / 2, img_dims[1]] # center vert
        ])"""
        # Coordinate mesh that covers the complete image
        img_pos_mesh = np.meshgrid(np.linspace(0, self.img_dims[0], num=10), np.linspace(0, self.img_dims[1], num=10))
        img_pos_mesh = np.array([img_pos_mesh[0].flatten(), img_pos_mesh[1].flatten()]).T
        coords = [self.img_pos_to_map_coords(p, z_coord=z_coord) for p in img_pos_mesh
                  for z_coord in np.linspace(self.cam_pos_3d[2] - 10, self.cam_pos_3d[2] + 10, 10)]
        coords = np.array(coords)
        reprojected_coords, _ = cv2.projectPoints(coords, self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
        reprojected_coords = reprojected_coords.reshape(-1, 2)
        reproj_error = np.linalg.norm(reprojected_coords - img_pos_mesh.repeat(10, axis=0), axis=1)
        pan_angles, tilt_angles = self.get_pan_tilt_angles(coords)
        valid_pan_angles = np.logical_and(pan_angles >= -np.pi/2, pan_angles <= np.pi/2)
        valid_tilt_angles = np.logical_and(tilt_angles >= -np.pi/2, tilt_angles <= np.pi/2)
        valid_angles = np.logical_and(valid_pan_angles, valid_tilt_angles)
        #valid_angles = np.logical_and(valid_angles, reproj_error < 50)  # 50 pixels error
        #pan_tilt_points = np.array((pan_angles[valid_angles], tilt_angles[valid_angles])).T
        #pan_tilt_points[:, 1] = np.clip(pan_tilt_points[:, 1], -np.pi/2, np.pi/2)
        #self.pan_tilt_polygon = geom.MultiPoint(pan_tilt_points).convex_hull
        pan_angles = pan_angles[valid_angles]
        tilt_angles = tilt_angles[valid_angles]
        pos_pan_angles = pan_angles[pan_angles > 0]
        pos_pan_angles = pos_pan_angles[np.abs(pos_pan_angles - np.median(pos_pan_angles)) < np.std(pos_pan_angles)*2]
        neg_pan_angles = pan_angles[pan_angles < 0]
        neg_pan_angles = neg_pan_angles[np.abs(neg_pan_angles - np.median(neg_pan_angles)) < np.std(neg_pan_angles)*2]
        margin = 1.10 + np.mean(reproj_error > 50)
        self.max_pan_angle = np.max(pos_pan_angles) * margin if len(pos_pan_angles) > 0 else self.pan_angle
        self.min_pan_angle = np.min(neg_pan_angles) * margin if len(neg_pan_angles) > 0 else self.pan_angle
        #self.max_pan_angle = np.quantile(pan_angles[pan_angles > 0], 0.95)
        #self.min_pan_angle = np.quantile(pan_angles[pan_angles < 0], 0.05)
        self.max_tilt_angle = np.max(tilt_angles) * margin if len(tilt_angles) > 0 else self.tilt_angle
        self.min_tilt_angle = np.min(tilt_angles) * margin if len(tilt_angles) > 0 else self.tilt_angle
        #print(f"Pan angles range: {self.min_pan_angle*180/np.pi} to {self.max_pan_angle*180/np.pi}")
        #print(f"Tilt angles range: {self.min_tilt_angle*180/np.pi} to {self.max_tilt_angle*180/np.pi}")

    def print_calib_info(self):
        #print(f'Estimated camera parameters (RMS={self.rms:.3f}):')
        print(f'  mtx: \n{self.mtx}')
        print(f'  dist: \n{self.dist}')
        print(f'  rvecs: {self.rvecs[0].flatten()}')
        print(f'  tvecs: {self.tvecs[0].flatten()}')
        print(f'  cam_pos_3d_est: {self.cam_pos_3d_est.flatten()}')
        print(f'  z_vanish_point: {self.z_vanish_point.flatten()}')
        print(f'  R|t: \n{self.Rt}')

    def get_pan_tilt_angles(self, points_3d):
        # Obtain pan and tilt angles from point to camera position
        point_to_cam_vecs = np.array(points_3d) - self.cam_pos_3d_est #self.cam_pos_3d
        pan_angles = np.arctan2(point_to_cam_vecs[:, 1], point_to_cam_vecs[:, 0])
        tilt_angles = np.arctan2(point_to_cam_vecs[:, 2], np.linalg.norm(point_to_cam_vecs[:, :2], axis=1))
        pan_angles = pan_angles - self.pan_angle
        tilt_angles = tilt_angles - self.tilt_angle
        # normalize angles between -pi and pi
        pan_angles = (pan_angles + np.pi) % (2 * np.pi) - np.pi
        tilt_angles = (tilt_angles + np.pi) % (2 * np.pi) - np.pi
        return pan_angles, tilt_angles

    def is_point_in_fov(self, point_3d, fov_x=None, fov_y=None):
        """
        Returns True if the point is in the FOV of the camera. Also returns the pan and tilt angles of the point respect
        to the camera.
        """
        # Obtain pan and tilt angles from point to camera position
        pan_angle, tilt_angle = self.get_pan_tilt_angles([point_3d])

        if fov_x is not None or fov_y is not None or not hasattr(self, 'pan_tilt_polygon'):
            min_pan = self.min_pan_angle if fov_x is None else -fov_x/2
            max_pan = self.max_pan_angle if fov_x is None else fov_x/2
            min_tilt = self.min_tilt_angle if fov_y is None else -fov_y/2
            max_tilt = self.max_tilt_angle if fov_y is None else fov_y/2
            # Check if the point is in the FOV of the camera
            in_fov = min_pan <= pan_angle[0] <= max_pan and min_tilt <= tilt_angle[0] <= max_tilt
        else:
            # Check if the point is in the FOV of the camera
            assert hasattr(self, 'pan_tilt_polygon')
            in_fov = self.pan_tilt_polygon.contains(geom.Point(pan_angle[0], tilt_angle[0]))

        return in_fov, pan_angle[0], tilt_angle[0]

    def img_pos_to_map_coords(self, img_pos, img_dims=None, z_coord=0):
        """
        img_pos: 2D point in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coord: the z real-world coordinate of the point
        Returns: 3D point in the ground plane (real world coordinates)
        """
        if img_dims is None:
            img_dims = self.img_dims

        pos = np.array(img_pos) / np.array(img_dims) * self.img_dims

        undistortPoints = cv2.undistortPoints
        if self.fisheye_model:
            undistortPoints = cv2.fisheye.undistortPoints

        # Obtain the reprojection error and decide the method to use
        pos_undist = undistortPoints(np.expand_dims([pos], axis=0), self.mtx, self.dist, R=self.mtx).squeeze()
        #pos_reproj = opencv_distort_point(pos_undist, self.mtx, self.dist)
        #distortion_error = np.linalg.norm(pos_reproj - pos)

        def img_pos_to_coords_0(pos):
            pos = undistortPoints(np.expand_dims([pos], axis=0), self.mtx, self.dist)
            pos = np.atleast_2d(np.hstack([pos.squeeze(), 1])).T
            R1 = np.vstack(self.Rt[:, 0])
            R2 = np.vstack(self.Rt[:, 1])
            R3 = np.vstack(self.Rt[:, 2])
            t = np.vstack(self.Rt[:, 3])
            mat = np.hstack([R1, R2, R3 * z_coord + t])
            try:
                map_coords = np.linalg.solve(mat, pos)
                map_coords = cv2.convertPointsFromHomogeneous(map_coords.T)
                return np.hstack([map_coords.flatten(), z_coord])
            except np.linalg.LinAlgError:
                print(f"WARNING: img_pos_to_coords_0: Singular matrix")
                return np.array([np.nan, np.nan, np.nan])

        def img_pos_to_coords_1(pos):
            pos = np.atleast_2d(np.hstack([pos.squeeze(), 1])).T
            P1 = np.vstack(self.P[:, 0])
            P2 = np.vstack(self.P[:, 1])
            P3 = np.vstack(self.P[:, 2])
            P4 = np.vstack(self.P[:, 3])
            mat = np.hstack([P1, P2, P3 * z_coord + P4])
            map_coords = np.linalg.solve(mat, pos)
            map_coords = cv2.convertPointsFromHomogeneous(map_coords.T)
            return np.hstack([map_coords.flatten(), z_coord])

        def img_pos_to_coords_2(pos):
            pos = np.hstack([pos.squeeze(), 1])
            H_cam2gp = np.linalg.inv(np.hstack([self.P[:, 0:2], self.P[:, 3:]]))
            map_coords_ground = H_cam2gp @ pos
            map_coords_ground = cv2.convertPointsFromHomogeneous(np.atleast_2d(map_coords_ground)).squeeze()
            # We know the camera position and the z coordinate of the point, so we can compute the distance to the camera
            cam_pos_2d = self.cam_pos_3d[:2].squeeze()
            dist_to_floor_proj = np.linalg.norm(map_coords_ground - cam_pos_2d)
            dist_to_cam = dist_to_floor_proj - z_coord * dist_to_floor_proj / self.cam_pos_3d[2]
            map_coords = cam_pos_2d + dist_to_cam * (map_coords_ground - cam_pos_2d) / dist_to_floor_proj
            return np.hstack([map_coords.flatten(), z_coord])

        estimations = np.zeros((5, 3))
        estimations[0] = img_pos_to_coords_0(pos)
        estimations[1] = img_pos_to_coords_1(pos)
        estimations[2] = img_pos_to_coords_2(pos)
        estimations[3] = img_pos_to_coords_1(pos_undist)
        estimations[4] = img_pos_to_coords_2(pos_undist)

        # Choose the best estimation
        if self.fisheye_model:
            est_reproj, _ = cv2.fisheye.projectPoints(np.expand_dims(estimations, axis=0), self.rvecs[0],
                                                      self.tvecs[0], self.mtx.astype(np.float64),
                                                      self.dist.astype(np.float64))
            est_reproj = est_reproj.squeeze()
        else:
            est_reproj = opencv_project_points_safe(estimations, self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
        errors = np.linalg.norm(est_reproj - img_pos, axis=1)
        best_error = np.min(errors)
        best_idx = np.argmin(errors)
        best_estimation = estimations[best_idx]

        #if best_error > 40:
            #print(f"WARNING: img_pos_to_map_coords: Reprojection error is too high: {best_error}. best_idx={best_idx}")

        return best_estimation

    def img_pos_to_map_coords_multi(self, img_pos_multi, img_dims=None, z_coords=None):
        """
        img_pos_multi: 2D points in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coords: the z real-world coordinates of the points
        Returns: 3D points in the ground plane (real world coordinates)
        """
        if z_coords is None:
            z_coords = np.zeros(img_pos_multi.shape[0])

        map_coords = np.zeros((img_pos_multi.shape[0], 3))
        for i in range(img_pos_multi.shape[0]):
            map_coords[i] = self.img_pos_to_map_coords(img_pos_multi[i], img_dims, z_coords[i])

        return map_coords

    def map_coords_to_img_pos(self, map_coords, img_dims=None):
        """
        map_coords: 3D point in any position (real world coordinates)
        img_dims: the dimensions of the image (width, height)
        Returns: 2D point in image coordinates
        """
        if img_dims is None:
            img_dims = self.img_dims
        orig_shape = map_coords.shape
        map_coords = np.atleast_2d(map_coords)
        if map_coords.shape[1] == 2:
            map_coords = np.hstack([map_coords, np.zeros((map_coords.shape[0], 1))])
            #map_coords = np.hstack([map_coords, 0])

        if self.fisheye_model:
            img_pos, _ = cv2.fisheye.projectPoints(np.expand_dims(map_coords, axis=0), self.rvecs[0],
                                                      self.tvecs[0], self.mtx.astype(np.float64),
                                                      self.dist.astype(np.float64))
            img_pos = img_pos.squeeze() / self.img_dims * np.array(img_dims)
            if len(orig_shape) == 2:
                img_pos = np.atleast_2d(img_pos)

            return img_pos

        img_pos, _ = cv2.projectPoints(map_coords, self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
        img_pos = img_pos.reshape(-1, 2)
        points_in_fov = [self.is_point_in_fov(p) for p in map_coords]
        in_fov, pan_v, tilt_v = np.array(points_in_fov).T
        in_fov = in_fov.astype(np.bool)
        if not all(in_fov):
            nfov_pos = opencv_project_points_safe(map_coords[~in_fov], self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
            nfov_pos = np.atleast_2d(nfov_pos.squeeze())
            img_pos[~in_fov] = nfov_pos
            # Ensure the out of view points are not in the image
            out_of_fov_left = np.logical_and(pan_v > self.max_pan_angle, ~in_fov)
            out_of_fov_right = np.logical_and(pan_v < self.min_pan_angle, ~in_fov)
            out_of_fov_top = np.logical_and(tilt_v > self.max_tilt_angle, ~in_fov)
            out_of_fov_bottom = np.logical_and(tilt_v < self.min_tilt_angle, ~in_fov)
            #assert all(out_of_fov_left | out_of_fov_right | out_of_fov_top | out_of_fov_bottom == ~in_fov)
            if any(out_of_fov_left):
                img_pos[out_of_fov_left] = np.array((np.clip(img_pos[out_of_fov_left, 0], -np.inf, -1), img_pos[out_of_fov_left][:, 1])).T
            if any(out_of_fov_right):
                img_pos[out_of_fov_right] = np.array((np.clip(img_pos[out_of_fov_right, 0], img_dims[0] + 1, np.inf), img_pos[out_of_fov_right][:, 1])).T
            if any(out_of_fov_top):
                img_pos[out_of_fov_top] = np.array((img_pos[out_of_fov_top][:, 0], np.clip(img_pos[out_of_fov_top, 1], -np.inf, -1))).T
            if any(out_of_fov_bottom):
                img_pos[out_of_fov_bottom] = np.array((img_pos[out_of_fov_bottom][:, 0], np.clip(img_pos[out_of_fov_bottom, 1], img_dims[1] + 1, np.inf))).T
            """# Filter the points clearly out of FOV (behind camera)
            behind_camera = np.abs(pan_v) > 160 / 180 * np.pi
            behind_camera = np.logical_or(behind_camera, np.abs(tilt_v) > 160 / 180 * np.pi)
            if np.any(behind_camera):
                pan_sign_to_val = {-1: img_dims[0]+10, 0: img_dims[0]/2, 1: -10}
                tilt_sign_to_val = {-1: img_dims[1]+10, 0: img_dims[1]/2, 1: -10}
                out_values = [(pan_sign_to_val[np.sign(pan)], tilt_sign_to_val[np.sign(tilt)]) for in_fov, pan, tilt in points_in_fov]
                img_pos[behind_camera] = np.array(out_values)[behind_camera]"""

        # check the reprojection error
        coords_reproj = self.img_pos_to_map_coords_multi(img_pos, z_coords=map_coords[:, 2])
        reproj_error = np.linalg.norm(coords_reproj - map_coords, axis=1)
        #if max(reproj_error) > 0.2:
            #print("WARNING: map_coords_to_img_pos: reprojection error is too large:", max(reproj_error))

        img_pos = img_pos.squeeze() / self.img_dims * np.array(img_dims)
        if len(orig_shape) == 2:
            img_pos = np.atleast_2d(img_pos)

        return img_pos



class OpenCVCalibrator:
    """ Calibration using a set of point correspondences and allowing to estimate the camera distortion. """

    def __init__(self, map_pos, pixel_pos, img_dims, estimate_distortion=False, fisheye_model=False, cam_pos_3d=None,
                 intr_mtx=None, dist_coeffs=None, flags=0, pan_angles=None, tilt_angles=None, safe_distortion=True):
        """
        map_pos: list of 3D points in several planes (real world coordinates)
        pixel_pos: list of 2D points in image coordinates
        img_dims: the dimensions of the image (width, height)
        estimate_distortion: if True, the distortion coefficients are estimated
        fisheye_model: if True, the fisheye model is used
        """
        self.img_dims = img_dims
        self.fisheye_model = fisheye_model
        P, mtx, dist, rvecs, tvecs, cam_pos_3d_est, rms = opencv_calibration(
            map_pos, pixel_pos, img_dims,estimate_distortion, fisheye_model,
            intr_mtx=intr_mtx, dist_coeffs=dist_coeffs, flags=flags, safe_distortion=safe_distortion)
        self.P = P
        self.mtx = mtx
        self.dist = dist
        self.rvecs = rvecs
        self.tvecs = tvecs
        R = cv2.Rodrigues(rvecs[0])[0]
        t = tvecs[0]
        self.Rt = np.concatenate([R, t], axis=-1)  # [R|t]
        self.cam_pos_3d_est = cam_pos_3d_est.squeeze()
        if cam_pos_3d is not None:
            if not np.allclose(self.cam_pos_3d_est, cam_pos_3d, atol=0.005):
                print(f'WARNING: Estimated camera position: {self.cam_pos_3d_est} vs {cam_pos_3d}')
            self.cam_pos_3d = np.array(cam_pos_3d).squeeze()
        else:
            self.cam_pos_3d = self.cam_pos_3d_est.squeeze()

        self.rms = rms
        if rms > 5:
            print("WARNING: High RMS calibration error:", rms)

        if fisheye_model:
            self.z_vanish_point, _ = cv2.fisheye.projectPoints(np.array([[[0, 0, 1]]], dtype=np.float64),
                                                               rvecs[0], np.zeros(3), mtx.astype(np.float64),
                                                               dist.astype(np.float64))
            self.x_vanish_point, _ = cv2.fisheye.projectPoints(np.array([[[1, 0, 0]]], dtype=np.float64),
                                                               rvecs[0], np.zeros(3), mtx.astype(np.float64),
                                                               dist.astype(np.float64))
            self.y_vanish_point, _ = cv2.fisheye.projectPoints(np.array([[[0, 1, 0]]], dtype=np.float64),
                                                               rvecs[0], np.zeros(3), mtx.astype(np.float64),
                                                               dist.astype(np.float64))
        else:
            # TODO: ignore distortion to avoid problems
            self.z_vanish_point, _ = cv2.projectPoints(np.atleast_2d(np.array([0, 0, 1], dtype=np.float32)), rvecs[0],
                                                       np.zeros(3), mtx, dist)

            self.x_vanish_point, _ = cv2.projectPoints(np.atleast_2d(np.array([1, 0, 0], dtype=np.float32)), rvecs[0],
                                                       np.zeros(3), mtx, dist)

            self.y_vanish_point, _ = cv2.projectPoints(np.atleast_2d(np.array([0, 1, 0], dtype=np.float32)), rvecs[0],
                                                       np.zeros(3), mtx, dist)

        self.z_vanish_point = self.z_vanish_point.flatten()
        self.x_vanish_point = self.x_vanish_point.flatten()
        self.y_vanish_point = self.y_vanish_point.flatten()

        cam_direction_vec = (R.T @ (np.array([[0,0,1]]).T)).squeeze()
        self.pan_angle = np.arctan2(cam_direction_vec[1], cam_direction_vec[0])
        self.tilt_angle = np.arctan2(cam_direction_vec[2], np.linalg.norm(cam_direction_vec[:2]))
        #print(f"Pan angle: {self.pan_angle*180/np.pi}")
        #print(f"Tilt angle: {self.tilt_angle*180/np.pi}")
        self.calib_fov_x, self.calib_fov_y = get_camera_fov(self.mtx, self.img_dims, fov_unit='deg')

        if fisheye_model:
            return

        # get max and minimum pan and tilt angles
        if pan_angles is not None:
            assert tilt_angles is not None
            angle_pts = np.array([
                [pan_angles[0], tilt_angles[0]], [pan_angles[0], tilt_angles[1]],
                [pan_angles[1], tilt_angles[1]], [pan_angles[1], tilt_angles[0]]
            ])
            #self.pan_tilt_polygon = geom.MultiPoint(angle_pts).convex_hull
            self.max_pan_angle = np.max(pan_angles)
            self.min_pan_angle = np.min(pan_angles)
            self.max_tilt_angle = np.max(tilt_angles)
            self.min_tilt_angle = np.min(tilt_angles)
        else:
            """img_pos_mesh = np.array([
                [0, 0], [self.img_dims[0], 0],  # top
                [self.img_dims[0], self.img_dims[1]], [0, self.img_dims[1]],  # bottom
                [0, img_dims[1] / 2], [img_dims[0], img_dims[1] / 2], # center horiz
                [img_dims[0] / 2, 0], [img_dims[0] / 2, img_dims[1]] # center vert
            ])"""
            # Coordinate mesh that covers the complete image
            img_pos_mesh = np.meshgrid(np.linspace(0, self.img_dims[0], num=10), np.linspace(0, self.img_dims[1], num=10))
            img_pos_mesh = np.array([img_pos_mesh[0].flatten(), img_pos_mesh[1].flatten()]).T
            coords = [self.img_pos_to_map_coords(p, z_coord=z_coord) for p in img_pos_mesh
                      for z_coord in np.linspace(self.cam_pos_3d[2] - 10, self.cam_pos_3d[2] + 10, 10)]
            coords = np.array(coords)
            reprojected_coords, _ = cv2.projectPoints(coords, self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
            reprojected_coords = reprojected_coords.reshape(-1, 2)
            reproj_error = np.linalg.norm(reprojected_coords - img_pos_mesh.repeat(10, axis=0), axis=1)
            pan_angles, tilt_angles = self.get_pan_tilt_angles(coords)
            valid_pan_angles = np.logical_and(pan_angles >= -np.pi/2, pan_angles <= np.pi/2)
            valid_tilt_angles = np.logical_and(tilt_angles >= -np.pi/2, tilt_angles <= np.pi/2)
            valid_angles = np.logical_and(valid_pan_angles, valid_tilt_angles)
            #valid_angles = np.logical_and(valid_angles, reproj_error < 50)  # 50 pixels error
            #pan_tilt_points = np.array((pan_angles[valid_angles], tilt_angles[valid_angles])).T
            #pan_tilt_points[:, 1] = np.clip(pan_tilt_points[:, 1], -np.pi/2, np.pi/2)
            #self.pan_tilt_polygon = geom.MultiPoint(pan_tilt_points).convex_hull
            pan_angles = pan_angles[valid_angles]
            tilt_angles = tilt_angles[valid_angles]
            pos_pan_angles = pan_angles[pan_angles > 0]
            pos_pan_angles = pos_pan_angles[np.abs(pos_pan_angles - np.median(pos_pan_angles)) < np.std(pos_pan_angles)*2]
            neg_pan_angles = pan_angles[pan_angles < 0]
            neg_pan_angles = neg_pan_angles[np.abs(neg_pan_angles - np.median(neg_pan_angles)) < np.std(neg_pan_angles)*2]
            margin = 1.10 + np.mean(reproj_error > 50)
            self.max_pan_angle = np.max(pos_pan_angles) * margin
            self.min_pan_angle = np.min(neg_pan_angles) * margin
            #self.max_pan_angle = np.quantile(pan_angles[pan_angles > 0], 0.95)
            #self.min_pan_angle = np.quantile(pan_angles[pan_angles < 0], 0.05)
            self.max_tilt_angle = np.max(tilt_angles) * margin
            self.min_tilt_angle = np.min(tilt_angles) * margin
        #print(f"Pan angles range: {self.min_pan_angle*180/np.pi} to {self.max_pan_angle*180/np.pi}")
        #print(f"Tilt angles range: {self.min_tilt_angle*180/np.pi} to {self.max_tilt_angle*180/np.pi}")

    def print_calib_info(self):
        print(f'Estimated camera parameters (RMS={self.rms:.3f}):')
        print(f'  mtx: \n{self.mtx}')
        print(f'  dist: \n{self.dist}')
        print(f'  rvecs: {self.rvecs[0].flatten()}')
        print(f'  tvecs: {self.tvecs[0].flatten()}')
        print(f'  cam_pos_3d_est: {self.cam_pos_3d_est.flatten()}')
        print(f'  z_vanish_point: {self.z_vanish_point.flatten()}')
        print(f'  R|t: \n{self.Rt}')

    def get_pan_tilt_angles(self, points_3d):
        # Obtain pan and tilt angles from point to camera position
        point_to_cam_vecs = np.array(points_3d) - self.cam_pos_3d_est #self.cam_pos_3d
        pan_angles = np.arctan2(point_to_cam_vecs[:, 1], point_to_cam_vecs[:, 0])
        tilt_angles = np.arctan2(point_to_cam_vecs[:, 2], np.linalg.norm(point_to_cam_vecs[:, :2], axis=1))
        pan_angles = pan_angles - self.pan_angle
        tilt_angles = tilt_angles - self.tilt_angle
        # normalize angles between -pi and pi
        pan_angles = (pan_angles + np.pi) % (2 * np.pi) - np.pi
        tilt_angles = (tilt_angles + np.pi) % (2 * np.pi) - np.pi
        return pan_angles, tilt_angles

    def is_point_in_fov(self, point_3d, fov_x=None, fov_y=None):
        """
        Returns True if the point is in the FOV of the camera. Also returns the pan and tilt angles of the point respect
        to the camera.
        """
        # Obtain pan and tilt angles from point to camera position
        pan_angle, tilt_angle = self.get_pan_tilt_angles([point_3d])

        if fov_x is not None or fov_y is not None or not hasattr(self, 'pan_tilt_polygon'):
            min_pan = self.min_pan_angle if fov_x is None else -fov_x/2
            max_pan = self.max_pan_angle if fov_x is None else fov_x/2
            min_tilt = self.min_tilt_angle if fov_y is None else -fov_y/2
            max_tilt = self.max_tilt_angle if fov_y is None else fov_y/2
            # Check if the point is in the FOV of the camera
            in_fov = min_pan <= pan_angle[0] <= max_pan and min_tilt <= tilt_angle[0] <= max_tilt
        else:
            # Check if the point is in the FOV of the camera
            assert hasattr(self, 'pan_tilt_polygon')
            in_fov = self.pan_tilt_polygon.contains(geom.Point(pan_angle[0], tilt_angle[0]))

        return in_fov, pan_angle[0], tilt_angle[0]

    def img_pos_to_map_coords(self, img_pos, img_dims=None, z_coord=0):
        """
        img_pos: 2D point in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coord: the z real-world coordinate of the point
        Returns: 3D point in the ground plane (real world coordinates)
        """
        if img_dims is None:
            img_dims = self.img_dims

        pos = np.array(img_pos) / np.array(img_dims) * self.img_dims

        undistortPoints = cv2.undistortPoints
        if self.fisheye_model:
            undistortPoints = cv2.fisheye.undistortPoints

        # Obtain the reprojection error and decide the method to use
        pos_undist = undistortPoints(np.expand_dims([pos], axis=0), self.mtx, self.dist, R=self.mtx).squeeze()
        #pos_reproj = opencv_distort_point(pos_undist, self.mtx, self.dist)
        #distortion_error = np.linalg.norm(pos_reproj - pos)

        def img_pos_to_coords_0(pos):
            pos = undistortPoints(np.expand_dims([pos], axis=0), self.mtx, self.dist)
            pos = np.atleast_2d(np.hstack([pos.squeeze(), 1])).T
            R1 = np.vstack(self.Rt[:, 0])
            R2 = np.vstack(self.Rt[:, 1])
            R3 = np.vstack(self.Rt[:, 2])
            t = np.vstack(self.Rt[:, 3])
            mat = np.hstack([R1, R2, R3 * z_coord + t])
            map_coords = np.linalg.solve(mat, pos)
            map_coords = cv2.convertPointsFromHomogeneous(map_coords.T)
            return np.hstack([map_coords.flatten(), z_coord])

        def img_pos_to_coords_1(pos):
            pos = np.atleast_2d(np.hstack([pos.squeeze(), 1])).T
            P1 = np.vstack(self.P[:, 0])
            P2 = np.vstack(self.P[:, 1])
            P3 = np.vstack(self.P[:, 2])
            P4 = np.vstack(self.P[:, 3])
            mat = np.hstack([P1, P2, P3 * z_coord + P4])
            map_coords = np.linalg.solve(mat, pos)
            map_coords = cv2.convertPointsFromHomogeneous(map_coords.T)
            return np.hstack([map_coords.flatten(), z_coord])

        def img_pos_to_coords_2(pos):
            pos = np.hstack([pos.squeeze(), 1])
            H_cam2gp = np.linalg.inv(np.hstack([self.P[:, 0:2], self.P[:, 3:]]))
            map_coords_ground = H_cam2gp @ pos
            map_coords_ground = cv2.convertPointsFromHomogeneous(np.atleast_2d(map_coords_ground)).squeeze()
            # We know the camera position and the z coordinate of the point, so we can compute the distance to the camera
            cam_pos_2d = self.cam_pos_3d[:2].squeeze()
            dist_to_floor_proj = np.linalg.norm(map_coords_ground - cam_pos_2d)
            dist_to_cam = dist_to_floor_proj - z_coord * dist_to_floor_proj / self.cam_pos_3d[2]
            map_coords = cam_pos_2d + dist_to_cam * (map_coords_ground - cam_pos_2d) / dist_to_floor_proj
            return np.hstack([map_coords.flatten(), z_coord])

        estimations = np.zeros((5, 3))
        estimations[0] = img_pos_to_coords_0(pos)
        estimations[1] = img_pos_to_coords_1(pos)
        estimations[2] = img_pos_to_coords_2(pos)
        estimations[3] = img_pos_to_coords_1(pos_undist)
        estimations[4] = img_pos_to_coords_2(pos_undist)

        # Choose the best estimation
        if self.fisheye_model:
            est_reproj, _ = cv2.fisheye.projectPoints(np.expand_dims(estimations, axis=0), self.rvecs[0],
                                                      self.tvecs[0], self.mtx.astype(np.float64),
                                                      self.dist.astype(np.float64))
            est_reproj = est_reproj.squeeze()
        else:
            est_reproj = opencv_project_points_safe(estimations, self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
        errors = np.linalg.norm(est_reproj - img_pos, axis=1)
        best_error = np.min(errors)
        best_idx = np.argmin(errors)
        best_estimation = estimations[best_idx]

        #if best_error > 40:
            #print(f"WARNING: img_pos_to_map_coords: Reprojection error is too high: {best_error}. best_idx={best_idx}")

        return best_estimation

    def img_pos_to_map_coords_multi(self, img_pos_multi, img_dims=None, z_coords=None):
        """
        img_pos_multi: 2D points in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coords: the z real-world coordinates of the points
        Returns: 3D points in the ground plane (real world coordinates)
        """
        if z_coords is None:
            z_coords = np.zeros(img_pos_multi.shape[0])

        map_coords = np.zeros((img_pos_multi.shape[0], 3))
        for i in range(img_pos_multi.shape[0]):
            map_coords[i] = self.img_pos_to_map_coords(img_pos_multi[i], img_dims, z_coords[i])

        return map_coords

    def map_coords_to_img_pos(self, map_coords, img_dims=None):
        """
        map_coords: 3D point in any position (real world coordinates)
        img_dims: the dimensions of the image (width, height)
        Returns: 2D point in image coordinates
        """
        if img_dims is None:
            img_dims = self.img_dims
        orig_shape = map_coords.shape
        map_coords = np.atleast_2d(map_coords)
        if map_coords.shape[1] == 2:
            map_coords = np.hstack([map_coords, np.zeros((map_coords.shape[0], 1))])
            #map_coords = np.hstack([map_coords, 0])

        if self.fisheye_model:
            img_pos, _ = cv2.fisheye.projectPoints(np.expand_dims(map_coords, axis=0), self.rvecs[0],
                                                      self.tvecs[0], self.mtx.astype(np.float64),
                                                      self.dist.astype(np.float64))
            img_pos = img_pos.squeeze() / self.img_dims * np.array(img_dims)
            if len(orig_shape) == 2:
                img_pos = np.atleast_2d(img_pos)

            return img_pos

        img_pos, _ = cv2.projectPoints(map_coords, self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
        img_pos = img_pos.reshape(-1, 2)
        points_in_fov = [self.is_point_in_fov(p) for p in map_coords]
        in_fov, pan_v, tilt_v = np.array(points_in_fov).T
        in_fov = in_fov.astype(np.bool)
        if not all(in_fov):
            nfov_pos = opencv_project_points_safe(map_coords[~in_fov], self.rvecs[0], self.tvecs[0], self.mtx, self.dist)
            nfov_pos = np.atleast_2d(nfov_pos.squeeze())
            img_pos[~in_fov] = nfov_pos
            # Ensure the out of view points are not in the image
            out_of_fov_left = np.logical_and(pan_v > self.max_pan_angle, ~in_fov)
            out_of_fov_right = np.logical_and(pan_v < self.min_pan_angle, ~in_fov)
            out_of_fov_top = np.logical_and(tilt_v > self.max_tilt_angle, ~in_fov)
            out_of_fov_bottom = np.logical_and(tilt_v < self.min_tilt_angle, ~in_fov)
            #assert all(out_of_fov_left | out_of_fov_right | out_of_fov_top | out_of_fov_bottom == ~in_fov)
            if any(out_of_fov_left):
                img_pos[out_of_fov_left] = np.array((np.clip(img_pos[out_of_fov_left, 0], -np.inf, -1), img_pos[out_of_fov_left][:, 1])).T
            if any(out_of_fov_right):
                img_pos[out_of_fov_right] = np.array((np.clip(img_pos[out_of_fov_right, 0], img_dims[0] + 1, np.inf), img_pos[out_of_fov_right][:, 1])).T
            if any(out_of_fov_top):
                img_pos[out_of_fov_top] = np.array((img_pos[out_of_fov_top][:, 0], np.clip(img_pos[out_of_fov_top, 1], -np.inf, -1))).T
            if any(out_of_fov_bottom):
                img_pos[out_of_fov_bottom] = np.array((img_pos[out_of_fov_bottom][:, 0], np.clip(img_pos[out_of_fov_bottom, 1], img_dims[1] + 1, np.inf))).T
            """# Filter the points clearly out of FOV (behind camera)
            behind_camera = np.abs(pan_v) > 160 / 180 * np.pi
            behind_camera = np.logical_or(behind_camera, np.abs(tilt_v) > 160 / 180 * np.pi)
            if np.any(behind_camera):
                pan_sign_to_val = {-1: img_dims[0]+10, 0: img_dims[0]/2, 1: -10}
                tilt_sign_to_val = {-1: img_dims[1]+10, 0: img_dims[1]/2, 1: -10}
                out_values = [(pan_sign_to_val[np.sign(pan)], tilt_sign_to_val[np.sign(tilt)]) for in_fov, pan, tilt in points_in_fov]
                img_pos[behind_camera] = np.array(out_values)[behind_camera]"""

        # check the reprojection error
        coords_reproj = self.img_pos_to_map_coords_multi(img_pos, z_coords=map_coords[:, 2])
        reproj_error = np.linalg.norm(coords_reproj - map_coords, axis=1)
        #if max(reproj_error) > 0.2:
            #print("WARNING: map_coords_to_img_pos: reprojection error is too large:", max(reproj_error))

        img_pos = img_pos.squeeze() / self.img_dims * np.array(img_dims)
        if len(orig_shape) == 2:
            img_pos = np.atleast_2d(img_pos)

        return img_pos


class FourPointsCalibrator:
    """ Allows to perform calibration using an homography transformation.
        The homography matrix coefs are obtained from the correspondence of four points.
        The homography matrix is:
            [a, b, c]
            [d, e, f]
            [g, h, 1]

        Homography transform code based on: https://arxiv.org/abs/1812.11209
    """

    def __init__(self, map_pos, pixel_pos, img_dims):
        """
        map_pos: list of 4 3D points in the ground plane (real world coordinates)
        pixel_pos: list of 4 2D points in image coordinates
        img_dims: the dimensions of the image (width, height)
        """
        map_pos = np.array(map_pos)
        assert map_pos.shape == (4, 3)
        assert np.all(map_pos[:, 2] == 0)
        pixel_pos = np.array(pixel_pos)
        assert pixel_pos.shape == (4, 2)
        self.img_dims = np.array(img_dims)
        assert self.img_dims.shape == (2,)

        rbox = pixel_pos / img_dims

        Xi = map_pos[:, :1]
        Yi = map_pos[:, 1:2]
        # Create the equation matrix
        A = np.vstack((rbox, np.zeros([4, 2])))
        A = np.hstack((A, np.array([1] * 4 + [0] * 4, ndmin=2).transpose()))
        A = np.hstack((A, np.vstack((np.zeros([4, 2]), rbox))))
        A = np.hstack((A, np.array([0] * 4 + [1] * 4, ndmin=2).transpose()))
        A = np.hstack((A, np.vstack((-Xi * rbox, -Yi * rbox))))
        B = np.vstack((Xi, Yi))
        # Solve the equation
        self.coefs_array = np.linalg.solve(A, B).flatten()

    def print_calib_info(self):
        print(f'Calibration coefficient array: {self.coefs_array}')
        print(f'Homography matrix:\n{self.get_homography_matrix()}')


    def img_pos_to_map_coords(self, img_pos, img_dims=None, z_coord=0):
        """
        img_pos: 2D point in image coordinates
        img_dims: the dimensions of the image (width, height)
        Returns: 3D point in the ground plane (real world coordinates)
        """
        assert z_coord == 0, "z_coord must be 0 with the FourPointsCalibrator"
        if img_dims is None:
            img_dims = self.img_dims

        (a, b, c, d, e, f, g, h) = self.coefs_array
        (xc, yc) = np.array(img_pos) / np.array(img_dims)
        denom = g * xc + h * yc + 1
        Xfloor = (a * xc + b * yc + c) / denom
        Yfloor = (d * xc + e * yc + f) / denom
        return np.array((Xfloor, Yfloor, 0.0))

    def map_coords_to_img_pos(self, map_coords, img_dims=None):
        """
        map_coords: 3D point in the ground plane (real world coordinates)
        img_dims: the dimensions of the image (width, height)
        Returns: 2D point in image coordinates
        """
        if img_dims is None:
            img_dims = self.img_dims
        (a, b, c, d, e, f, g, h) = self.coefs_array
        if len(map_coords) == 3:
            assert map_coords[2] == 0
        (Xfloor, Yfloor) = map_coords[0], map_coords[1]
        A = np.array([
            [g * Xfloor - a, h * Xfloor - b],
            [g * Yfloor - d, h * Yfloor - e]
        ])
        B = np.array([[c - Xfloor], [f - Yfloor]])
        img_pos = np.linalg.solve(A, B).flatten()
        img_pos = img_pos * np.array(img_dims)
        return img_pos

    def get_homography_matrix(self, img_dims=None):
        """
        Returns: the homography matrix for the given image dimensions
        """
        if img_dims is None:
            img_dims = self.img_dims
        (a, b, c, d, e, f, g, h) = self.coefs_array
        calib_homography = np.array([
            [a, b, c],
            [d, e, f],
            [g, h, 1]
        ]) / np.hstack([self.img_dims, 1])
        return calib_homography


class ProjectionMatrixCalibrator:
    """ Calibration using an already provided camera projection matrix. """

    def __init__(self, P_matrix, img_dims):
        self.P = P_matrix
        assert self.P.shape == (3, 4)
        self.img_dims = np.array(img_dims)
        assert self.img_dims.shape == (2,)
        self.H_gp2cam = np.hstack([self.P[:, 0:2], self.P[:, 3:]])
        self.H_cam2gp = np.linalg.inv(self.H_gp2cam)
        self.z_vanish_point = cv2.convertPointsFromHomogeneous(
            np.atleast_2d(P_matrix @ np.array([0, 0, 1, 0]))).flatten()
        self.x_vanish_point = cv2.convertPointsFromHomogeneous(
            np.atleast_2d(P_matrix @ np.array([1, 0, 0, 0]))).flatten()
        self.y_vanish_point = cv2.convertPointsFromHomogeneous(
            np.atleast_2d(P_matrix @ np.array([0, 1, 0, 0]))).flatten()
        intr_mtx, rot_mtx, trans_vec, _, _, _, _ = cv2.decomposeProjectionMatrix(P_matrix)
        trans_vec = cv2.convertPointsFromHomogeneous(trans_vec.T).flatten()
        self.cam_pos_3d_est = trans_vec


    def print_calib_info(self):
        print(f'Projection matrix:\n{self.P}')
        print(f'  img_dims: {self.img_dims}')
        print(f'  z_vanish_point: {self.z_vanish_point.flatten()}')
        print(f" - Camera position 3d: {self.cam_pos_3d_est}")

    def img_pos_to_map_coords_safe(self, img_pos, img_dims=None, z_coord=0):
        """
        img_pos: 2D point in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coord: the z real-world coordinate of the point
        Returns: 3D point in the ground plane (real world coordinates) or None if there is no solution.
        """
        if img_dims is None:
            img_dims = self.img_dims

        pos = np.array(img_pos) / np.array(img_dims) * self.img_dims
        pos = np.atleast_2d(np.hstack([pos.squeeze(), 1])).T
        P1 = np.vstack(self.P[:, 0])
        P2 = np.vstack(self.P[:, 1])
        P3 = np.vstack(self.P[:, 2])
        P4 = np.vstack(self.P[:, 3])
        mat = np.hstack([P1, P2, P3 * z_coord + P4])
        map_coords = np.linalg.solve(mat, pos)
        if map_coords[2] <= 0:
            return None
        map_coords = cv2.convertPointsFromHomogeneous(map_coords.T)
        return np.hstack([map_coords.flatten(), z_coord])

    def img_pos_to_map_coords(self, img_pos, img_dims=None, z_coord=0):
        """
        img_pos: 2D point in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coord: the z real-world coordinate of the point
        Returns: 3D point in the ground plane (real world coordinates)
        """
        if img_dims is None:
            img_dims = self.img_dims

        pos = np.array(img_pos) / np.array(img_dims) * self.img_dims
        pos = np.atleast_2d(np.hstack([pos.squeeze(), 1])).T
        P1 = np.vstack(self.P[:, 0])
        P2 = np.vstack(self.P[:, 1])
        P3 = np.vstack(self.P[:, 2])
        P4 = np.vstack(self.P[:, 3])
        mat = np.hstack([P1, P2, P3 * z_coord + P4])
        map_coords = np.linalg.solve(mat, pos)
        map_coords = cv2.convertPointsFromHomogeneous(map_coords.T)
        return np.hstack([map_coords.flatten(), z_coord])

    def map_coords_to_img_pos(self, map_coords, img_dims=None):
        """
        map_coords: 3D point in any position (real world coordinates)
        img_dims: the dimensions of the image (width, height)
        Returns: 2D point in image coordinates
        """
        if img_dims is None:
            img_dims = self.img_dims
        if len(map_coords) == 2:
            map_coords = np.hstack([map_coords, 0])
        map_coords = np.hstack([map_coords, 1])
        img_pos = self.P @ map_coords
        img_pos = cv2.convertPointsFromHomogeneous(np.atleast_2d(img_pos))
        img_pos = img_pos.flatten() / self.img_dims * np.array(img_dims)
        return img_pos




class TsaiCalibration:
    """ Calibration using the Tsai model parameters. TODO """

    def __init__(self, tsai_parameters, img_dims):
        """"
        Tsai parameters example:
        {
            "geometry": {
                "ncx": 7.9500000000e+02,
                "nfx": 7.5200000000e+02,
                "dx": 4.8500000000e-03,
                "dy": 4.6500000000e-03,
                "dpx": 5.1273271277e-03,
                "dpy": 4.6500000000e-03
            },
            "intrinsic": {
                "focal": 5.5549183034e+00,
                "kappa1": 5.1113043639e-03,
                "cx": 3.2422149053e+02,
                "cy": 2.8256650051e+02,
                "sx": 1.0937855397e+00
            },
            "extrinsic": {
                "tx": 8.2873214225e+02,
                "ty": -3.1754796051e+03,
                "tz": 3.5469298547e+04,
                "rx": 2.0405458695e+00,
                "ry": -8.9337703748e-01,
                "rz": -4.3056124791e-01
            }
        }
        """
        params = tsai_parameters
        self.img_dims = np.array(img_dims)

    def img_pos_to_map_coords(self, img_pos, img_dims=None, z_coord=0):
        """
        img_pos: 2D point in image coordinates
        img_dims: the dimensions of the image (width, height)
        z_coord: the z real-world coordinate of the point
        Returns: 3D point in the ground plane (real world coordinates)
        """
        pass

    def map_coords_to_img_pos(self, map_coords, img_dims=None):
        """
        map_coords: 3D point in any position (real world coordinates)
        img_dims: the dimensions of the image (width, height)
        Returns: 2D point in image coordinates
        """
        pass


# -*- coding: utf-8 -*-

import argparse
import copy
import json
import time
from datetime import datetime

import cv2
import numpy as np
from vidgear.gears import WriteGear

import node_config
from calibration import opencv_intrinsic_matrix_from_fov, OpenCVCalibrator, get_camera_fov
#from dataset_image_stream import DatasetImageStream
from imutils.video import FileVideoStream, VideoStream


SLIDER_MAX = 10000
SLIDER_CENTER = SLIDER_MAX // 2

def slider_value_convert(slider_value):
    return (slider_value-SLIDER_CENTER) / SLIDER_CENTER

def slider_value_convert_inv(converted_value):
    return converted_value * SLIDER_CENTER + SLIDER_CENTER

SLIDER_CONVERT_NAMES = ["k1", "k2", "k3", "p1", "p2"]

def get_slider_values(WINDOW_NAME):
    trackbar_names = ["fov_x", "fov_y", "focal_length", "k1", "k2", "k3", "p1", "p2", "alpha"]
    ret = {var_name: cv2.getTrackbarPos(var_name, WINDOW_NAME) for var_name in trackbar_names}
    for var_name in ret:
        if var_name in SLIDER_CONVERT_NAMES:
            ret[var_name] = slider_value_convert(ret[var_name])
        else:
            ret[var_name] /= 100
    return ret

def set_slider_values(WINDOW_NAME, values):
    for var_name, value in values.items():
        if var_name in SLIDER_CONVERT_NAMES:
            value = slider_value_convert_inv(value)
        else:
            value = value * 100
        cv2.setTrackbarPos(var_name, WINDOW_NAME, round(value))

def create_sliders(WINDOW_NAME):
    # slider callbacks: just for debugging
    def printSliderValues(x):
        print(get_slider_values(WINDOW_NAME), x)

    # create sliders
    cv2.createTrackbar("fov_x", WINDOW_NAME, 9000, 18000, printSliderValues)
    cv2.createTrackbar("fov_y", WINDOW_NAME, 9000, 18000, printSliderValues)
    cv2.createTrackbar("focal_length", WINDOW_NAME, 100, 1000, printSliderValues)
    cv2.createTrackbar("k1", WINDOW_NAME, SLIDER_CENTER, SLIDER_MAX, printSliderValues)
    cv2.createTrackbar("k2", WINDOW_NAME, SLIDER_CENTER, SLIDER_MAX, printSliderValues)
    cv2.createTrackbar("p1", WINDOW_NAME, SLIDER_CENTER, SLIDER_MAX, printSliderValues)
    cv2.createTrackbar("p2", WINDOW_NAME, SLIDER_CENTER, SLIDER_MAX, printSliderValues)
    cv2.createTrackbar("k3", WINDOW_NAME, SLIDER_CENTER, SLIDER_MAX, printSliderValues)
    cv2.createTrackbar("alpha", WINDOW_NAME, 0, 100, printSliderValues)



def main():
    # construct the argument parse and parse the arguments
    parser = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("-v", "--video", required=False, help="path to input video file or 0 for webcam")
    parser.add_argument("-d", "--data_dir", required=False, help="directory of the dataset with the image files")
    parser.add_argument("--input_fps", required=False, help="input data FPS", type=float)
    parser.add_argument('--res', help='Resolution', default='')
    parser.add_argument('--out_video', help='Output MP4 video.', required=False, default='')
    #parser.add_argument('--crop_roi', action='store_true', default=False)
    parser.add_argument('--alpha', default=None, type=float)
    parser.add_argument('--node_config', help='Loads the calibration info from the the node config file.', type=str)
    parser.add_argument('--fixed_calib', action='store_true', default=False)
    parser.add_argument('--disable_gui', action='store_true', default=False)

    args = parser.parse_args()

    out_res = None
    if args.res:
        x_size, y_size = str(args.res).split('x')
        out_res = (int(x_size), int(y_size))

    frame_number = 0

    if args.video is None and args.data_dir is None:
        parser.error('No input defined. Use video or data_dir options')

    if args.video is not None:
        if args.video.isdecimal():
            stream_number = int(args.video)
            print("[INFO] starting video file thread...")
            fvs = VideoStream(stream_number)
        else:
            video = args.video
            # start the file video stream thread and allow the buffer to
            # start to fill
            print("[INFO] starting video file thread...")
            fvs = FileVideoStream(video, queue_size=16)
    else:
        #print("[INFO] starting to read the image dataset in other thread...")
        #fvs = DatasetImageStream(args.data_dir, queue_size=16)
        raise NotImplementedError("DatasetImageStream is not implemented")

    input_fps = args.input_fps
    if input_fps is None:
        if args.video is not None:
            input_fps = fvs.stream.get(cv2.CAP_PROP_FPS)
    if input_fps is None:
        parser.error("input_fps required for dataset input")
    else:
        print(f"[INFO] {input_fps} FPS in source.")

    node_cfg = None
    if args.node_config:
        node_cfg = node_config.NodeConfig(args.node_config)


    if args.disable_gui:
        assert args.alpha is not None
        assert node_config is not None
        args.fixed_calib = True
        print("GUI disabled.")

    # Start the video stream thread
    fvs.start()

    disable_gui = args.disable_gui
    windowName = 'Video'
    if not disable_gui:
        cv2.namedWindow(windowName)
        cv2.moveWindow(windowName, 0, 0)

    writer = None
    last_key_pressed = -1

    program_init_time = time.monotonic()

    sliders_created = False
    read_next_frame = True
    image_bgr_full_res = None
    player_status = "stop" if not disable_gui else "play"

    old_params = None

    # loop over frames from the video file stream
    while fvs.more():

        if read_next_frame:
            frame_number += 1
            if args.video is not None:
                # Normal read from file
                image_bgr = fvs.read()
            else:
                # Read from dataset
                image_bgr, rel_path = fvs.read()
        else:
            image_bgr = image_bgr_full_res


        if image_bgr is None:
            break

        input_res = image_bgr.shape[1], image_bgr.shape[0]
        if out_res is None:
            out_res = input_res

        # Process the image

        if not sliders_created and not disable_gui:
            sliders_created = True
            create_sliders(windowName)

        if not disable_gui:
            c = get_slider_values(windowName)
            alpha = c["alpha"]
            if args.alpha is not None:
                alpha = args.alpha
                set_slider_values(windowName, {"alpha": args.alpha})
        else:
            alpha = args.alpha
            assert alpha is not None

        if node_cfg and (args.fixed_calib or frame_number == 1):
            #assert isinstance(node_cfg.calibrator, OpenCVCalibrator)
            calibrator = node_cfg.calibrator
            mtx = calibrator.mtx
            dist = calibrator.dist.flatten() if hasattr(calibrator, "dist") and calibrator.dist is not None else np.zeros(5)
            if not disable_gui:
                fov_x, fov_y = get_camera_fov(mtx, img_size=input_res, fov_unit='deg')
                slider_values = {
                    "fov_x": fov_x,
                    "fov_y": fov_y,
                    "focal_length": 1.0,
                    "k1": dist[0],
                    "k2": dist[1],
                    "k3": dist[4] if len(dist) > 4 else 0,
                    "p1": dist[2],
                    "p2": dist[3]
                }
                set_slider_values(windowName, slider_values)
        else:
            img_size = image_bgr.shape[1], image_bgr.shape[0]
            mtx = opencv_intrinsic_matrix_from_fov(c["fov_x"], c["fov_y"], img_size, focal_length=c["focal_length"])
            dist = np.array([c["k1"], c["k2"], c["p1"], c["p2"], c["k3"]])
            if node_cfg and node_cfg.fisheye_model:
                dist = np.array([c["k1"], c["k2"], c["p1"], c["p2"]])

        params = {
            "input_res": input_res,
            "out_res": out_res,
            "mtx": mtx.tolist(),
            "dist": dist.tolist(),
            "alpha": alpha
        }

        if old_params != params:
            if node_cfg and node_cfg.fisheye_model:
                newcameramtx = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(mtx, dist, input_res, np.eye(3),
                                                                                      balance=alpha, new_size=out_res)
            else:
                newcameramtx, roi = cv2.getOptimalNewCameraMatrix(mtx, dist, input_res, alpha=alpha, newImgSize=out_res)
            print(f"Input camera matrix:\n{mtx}")
            print(f"New camera matrix:\n{newcameramtx}")
            #print(f"ROI:{roi}")
            old_params = params

        image_bgr_full_res = image_bgr
        if node_cfg and node_cfg.fisheye_model:
            image_bgr = cv2.fisheye.undistortImage(image_bgr, mtx, dist, Knew=newcameramtx, new_size=out_res)
        else:
            image_bgr = cv2.undistort(image_bgr, mtx, dist,
                                      newCameraMatrix=newcameramtx)
            if out_res != input_res:
                image_bgr = image_bgr[0:out_res[1], 0:out_res[0]]


        """if args.crop_roi:
            # crop the image
            x, y, w, h = roi
            image_bgr = image_bgr[y:y + h, x:x + w]"""

        # Processing end

        if args.out_video != '' and read_next_frame:
            if writer is None:
                (h, w) = image_bgr.shape[:2]
                #fourcc = cv2.VideoWriter_fourcc(*'avc1')
                #writer = cv2.VideoWriter(args.out_video, fourcc, input_fps, (w, h), True)
                output_params = {"-input_framerate": input_fps, "-vcodec": "libx264", "-crf": 23, "-preset": "slow"}
                writer = WriteGear(output=args.out_video, **output_params)
            writer.write(image_bgr)

        if not disable_gui and cv2.getWindowProperty(windowName, cv2.WND_PROP_VISIBLE) <= 0:
            # Window closed
            break

        # show the frame and update the FPS counter
        if not disable_gui:
            cv2.imshow(windowName, image_bgr)

        wait_time_ms = 1 if player_status == "play" else 30
        #wait_time_ms = 0 if last_key_pressed == ord('n') else 1

        read_next_frame = False
        if not disable_gui:
            key = cv2.waitKey(wait_time_ms) & 0xFF
        else:
            key = -1
        if key == ord('q') or key == 27:  # q or escape
            break
        elif key == ord('n'): # n
            read_next_frame = True
            player_status = "stop"
        elif key == ord(' '):  # space
            if player_status == "play":
                player_status = "pause"
            else:
                player_status = "play"

        read_next_frame = read_next_frame or player_status == "play" or disable_gui

        last_key_pressed = key

    if writer:
        writer.close()

    # Cleanup
    cv2.destroyAllWindows()
    fvs.stop()

    print(frame_number, 'frames processed in', time.monotonic() - program_init_time, 'seconds.')


    if node_cfg and hasattr(node_cfg, "pixel_pos"):
        print("New pixel_pos values for the new video:")
        calibrator = node_cfg.calibrator
        if node_cfg.fisheye_model:
            pixel_pos = cv2.fisheye.undistortPoints(np.expand_dims(node_cfg.pixel_pos, axis=0).astype(np.float64),
                                                    mtx, dist, P=newcameramtx)
        else:
            pixel_pos = cv2.undistortPoints(np.expand_dims(node_cfg.pixel_pos, axis=0).astype(np.float64), mtx, dist,
                                            P=newcameramtx)
        print(json.dumps(pixel_pos.squeeze().tolist()))




if __name__ == '__main__':
    main()

import cv2
import numpy as np

# 1. crea el mapa de distorsión
intr_mtx = [[1253.7266845703125, 0.0, 979.3455810546875], [0.0, 1252.1595458984375, 540.3357543945312], [0.0, 0.0, 1.0]]
dist_coeffs = [0.32720544934272766, -0.7523931860923767, 0.0009610584820620716, -0.0007554328185506165, 0.0]

h, w = 1080, 1920   # sustituye por el tamaño de tu vídeo
K = np.array(intr_mtx)
D = np.array(dist_coeffs)

# R debe ser identidad (sin rectificación extra) y newCameraMatrix = K
map1, map2 = cv2.initInverseRectificationMap(
    cameraMatrix=K,
    distCoeffs=D,
    R=np.eye(3),
    newCameraMatrix=K,
    size=(w, h),
    m1type=cv2.CV_32FC1
)

# 2. abre vídeo
cap = cv2.VideoCapture('circle_optitrack.csv_1751974587.mp4')
fourcc = cv2.VideoWriter_fourcc(*'mp4v')
out   = cv2.VideoWriter('redistorted_output.mp4', fourcc, 30, (w, h))

while True:
    ret, frame = cap.read()
    if not ret: break

    # 3. aplica remapeo: de rectificado a distorsionado
    frame_dist = cv2.remap(frame, map1, map2, interpolation=cv2.INTER_LINEAR)

    out.write(frame_dist)

cap.release()
out.release()

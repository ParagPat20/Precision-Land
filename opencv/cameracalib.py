#!/usr/bin/env python

"""
From https://opencv-python-tutroals.readthedocs.org/en/latest/py_tutorials/py_calib3d/py_calibration/py_calibration.html#calibration

Calling:
cameracalib.py  <folder> <image type> <num rows> <num cols> <cell dimension>

like cameracalib.py folder_name png

--h for help
"""
__author__ = "Tiziano Fiorenzani"
__date__ = "01/06/2018"

import os
if not os.environ.get("DISPLAY"):
    os.environ["QT_QPA_PLATFORM"] = "offscreen"

import numpy as np
import cv2
import glob
import sys
import argparse
import shutil
import time

# Raspberry Pi AI Camera (Sony IMX500), for the sanity check of the result.
IMX500_FOCAL_MM = 4.74
IMX500_PIXEL_UM = 1.55
IMX500_FULL_W, IMX500_FULL_H = 4056, 3040
OPENCV_DIR = os.path.dirname(os.path.abspath(__file__))

#---------------------- SET THE PARAMETERS
# Defaults match the printed board used for the drone camera: 9x6 squares = 8x5 INNER corners.
# (OpenCV counts the inner corners where four squares meet, not the squares.)
nRows = 8
nCols = 5
dimension = 25 #- mm, side of one square (only affects the board pose, not the calibration)

workingFolder   = "./camera_01"
imageType       = 'jpg'
#------------------------------------------

# --no-install: only write the result into the image folder, not where the drone loads it.
install = "--no-install" not in sys.argv
sys.argv = [a for a in sys.argv if a != "--no-install"]

if len(sys.argv) < 6:
        print("\n Not enough inputs are provided. Using the default values.\n\n" \
              " type -h for help")
else:
    workingFolder   = sys.argv[1]
    imageType       = sys.argv[2]
    nRows           = int(sys.argv[3])
    nCols           = int(sys.argv[4])
    dimension       = float(sys.argv[5])

# termination criteria for the sub-pixel corner refinement
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    
# prepare object points, like (0,0,0), (1,0,0), (2,0,0) ....,(6,5,0)
objp = np.zeros((nRows*nCols,3), np.float32)
objp[:,:2] = np.mgrid[0:nCols,0:nRows].T.reshape(-1,2) * dimension  # mm

# Arrays to store object points and image points from all the images.
objpoints = [] # 3d point in real world space
imgpoints = [] # 2d points in image plane.    

if '-h' in sys.argv or '--h' in sys.argv:
    print("\n IMAGE CALIBRATION GIVEN A SET OF IMAGES")
    print(" call: python cameracalib.py <folder> <image type> <inner corners rows (8)> <inner corners cols (5)> <square mm (25)> [--no-install]")
    print("\n The script will look for every image in the provided folder and will show the pattern found." \
          " User can skip the image pressing ESC or accepting the image with RETURN. " \
          " At the end the end the following files are created:" \
          "  - cameraDistortion.txt" \
          "  - cameraMatrix.txt \n\n")

    sys.exit()

# Find the images files
filename    = workingFolder + "/*." + imageType
images      = glob.glob(filename)

print(len(images))
if len(images) < 9:
    print("Not enough images were found: at least 9 shall be provided!!!")
    sys.exit()



else:
    nPatternFound = 0
    imgNotGood = images[1]
    image_size = None

    for fname in images:
        if 'calibresult' in fname: continue
        #-- Read the file and convert in greyscale
        img     = cv2.imread(fname)
        gray    = cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)

        print("Reading image ", fname)
        if image_size is None:
            image_size = gray.shape[::-1]
        elif gray.shape[::-1] != image_size:
            print(f"  Skipped: size {gray.shape[::-1]} differs from {image_size}")
            continue

        # Find the chess board corners
        ret, corners = cv2.findChessboardCorners(gray, (nCols,nRows),None)

        # If found, add object points, image points (after refining them)
        if ret == True:
            #--- Sometimes, Harris corners fails with crappy pictures, so
            corners2 = cv2.cornerSubPix(gray,corners,(11,11),(-1,-1),criteria)

            # Check if display is available
            has_display = bool(os.environ.get("DISPLAY"))
            if has_display:
                try:
                    cv2.drawChessboardCorners(img, (nCols,nRows), corners2,ret)
                    cv2.imshow('img',img)
                    print("Pattern found! Press ESC to skip or ENTER to accept")
                    k = cv2.waitKey(0) & 0xFF
                    if k == 27: #-- ESC Button
                        print("Image Skipped")
                        imgNotGood = fname
                        continue
                except Exception:
                    print("Pattern found! (Display unavailable, auto-accepted)")
            else:
                print("Pattern found! (Headless mode: auto-accepted)")

            print("Image accepted")
            nPatternFound += 1
            objpoints.append(objp)
            imgpoints.append(corners2)
        else:
            imgNotGood = fname


try:
    cv2.destroyAllWindows()
except Exception:
    pass

if (nPatternFound > 1):
    print("Found %d good images" % (nPatternFound))
    # k3 is fixed at 0: with a moderate field of view it is not observable from board images
    # and fitting it tends to give large, unstable values that hurt accuracy at the edges.
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, image_size, None, None,
                                                       flags=cv2.CALIB_FIX_K3)

    # Undistort an image
    img = cv2.imread(imgNotGood)
    h,  w = img.shape[:2]
    print("Image to undistort: ", imgNotGood)
    newcameramtx, roi=cv2.getOptimalNewCameraMatrix(mtx,dist,(w,h),1,(w,h))

    # undistort
    mapx,mapy = cv2.initUndistortRectifyMap(mtx,dist,None,newcameramtx,(w,h),5)
    dst = cv2.remap(img,mapx,mapy,cv2.INTER_LINEAR)

    # crop the image
    x,y,w,h = roi
    dst = dst[y:y+h, x:x+w]
    print("ROI: ", x, y, w, h)

    cv2.imwrite(workingFolder + "/calibresult.png",dst)
    print("Calibrated picture saved as calibresult.png")
    print("Calibration Matrix: ")
    print(mtx)
    print("Disortion: ", dist)

    #--------- Save result
    filename = workingFolder + "/cameraMatrix.txt"
    np.savetxt(filename, mtx, delimiter=',')
    filename = workingFolder + "/cameraDistortion.txt"
    np.savetxt(filename, dist, delimiter=',')

    mean_error = 0
    for i in range(len(objpoints)):
        imgpoints2, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], mtx, dist)
        error = cv2.norm(imgpoints[i],imgpoints2, cv2.NORM_L2)/len(imgpoints2)
        mean_error += error

    mean_error /= len(objpoints)
    print("total error: ", mean_error)
    rms = ret  # cv2.calibrateCamera returns the RMS reprojection error in pixels

    # Board coverage and tilt: small, straight-on boards leave the focal length poorly defined.
    w_img, h_img = image_size
    areas = []
    for pts in imgpoints:
        xy = pts.reshape(-1, 2)
        areas.append(np.ptp(xy[:, 0]) * np.ptp(xy[:, 1]) / (w_img * h_img) * 100)
    tilts = [np.degrees(np.arccos(abs(cv2.Rodrigues(r)[0][2, 2]))) for r in rvecs]

    # ---- Sanity check against the IMX500 geometry
    scale = max(w_img / IMX500_FULL_W, h_img / IMX500_FULL_H)
    f_nominal = IMX500_FOCAL_MM / (IMX500_PIXEL_UM * 1e-3) * scale
    print("\n==== CHECK ====")
    print(f"Image size        : {w_img}x{h_img}")
    print(f"Focal length      : fx={mtx[0,0]:.1f}  fy={mtx[1,1]:.1f} px  (IMX500 nominal ~{f_nominal:.0f} px, "
          f"{(mtx[0,0]/f_nominal-1)*100:+.1f}%)")
    print(f"Principal point   : cx={mtx[0,2]:.1f}  cy={mtx[1,2]:.1f} px  (image centre {(w_img-1)/2:.1f}, {(h_img-1)/2:.1f})")
    print(f"Reprojection RMS  : {rms:.3f} px  ({'good' if rms < 0.3 else 'fair' if rms < 0.5 else 'poor'}: under 0.3 is good)")
    print(f"Board area        : median {np.median(areas):.0f}% of the frame (want 25-60%)")
    print(f"Board tilt        : median {np.median(tilts):.0f} deg, max {max(tilts):.0f} deg (want many views at 30-45 deg)")
    if np.median(areas) < 20 or np.median(tilts) < 20:
        print("WARNING: board too small or too straight-on in most images; the focal length is "
              "poorly defined. Retake with the board closer and tilted.")
    if abs(mtx[0,0]/f_nominal - 1) > 0.10:
        print("WARNING: focal length is more than 10% from the IMX500 nominal value. Check that the "
              "snapshots were taken at the drone's resolution with save_snapshots.py.")

    # ---- Install where the drone loads it (main.py load_camera_intrinsics)
    if install:
        stamp = time.strftime("%Y%m%d_%H%M%S")
        for kind, data in (("cameraMatrix", mtx), ("cameraDistortion", dist)):
            dest = os.path.join(OPENCV_DIR, f"{kind}_imx500_{w_img}x{h_img}.txt")
            if os.path.isfile(dest):
                backup = dest.replace(".txt", f".bak_{stamp}.txt")
                shutil.copy2(dest, backup)
                print(f"Old file backed up: {backup}")
            np.savetxt(dest, data, delimiter=',')
            print(f"Installed for the drone: {dest}")
        print("Restart the drone software to use the new calibration.")

else:
    print("In order to calibrate you need at least 9 good pictures... try again")

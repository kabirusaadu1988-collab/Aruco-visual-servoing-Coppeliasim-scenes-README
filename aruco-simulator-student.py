import numpy as np
import cv2
from time import sleep
from coppeliasim_zmqremoteapi_client import RemoteAPIClient # install with pip if required 
# consider using pip install opencv-contrib-python --user to allow access to the aruco module of OpenCV
#.......................
# application "constants" 
iSLEEP_TIME_MS = 10         # sleep time (in ms) for cv2.waitKey() function
iTARGET  = 2                # ID of the ARUCO marker we want to detect
Smax     = 10000            # maximum apparent size to be reached by the target aruco in the image
#&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&
# set the robot's wheels velocities
#&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&
def setRobotVelocities( vLeft, vRight ):
    global hMotorLeft
    global hMotorRight
    global sim
    sim.setJointTargetVelocity(hMotorLeft, vLeft)
    sim.setJointTargetVelocity(hMotorRight, vRight)
#&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&
# wrapper to convert V-REP image data to OpenCV image format
# IN : 
#   imgRes  : resolution of the image [rows, columns]
#   imgData : image data (in row-major order, RGB format)
#&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&
def VREP2CV2ImageWrapper( imgRes, imgData ):
    imgShape = [imgRes[0],imgRes[1],3]
    cvImg = np.zeros(imgShape, dtype = np.uint8 )
    index = 0
    for i in range(imgRes[0]):
        for j in range(imgRes[1]):
            # V-REP travaille en RGB, et OpenCV en BGR...
            # il faut de plus inverser l'ordre des lignes
            cvImg[imgRes[0] -1 - i,j,2] = imgData[index]
            cvImg[imgRes[0] -1 - i,j,1] = imgData[index+1]
            cvImg[imgRes[0] -1 - i,j,0] = imgData[index+2]
            index = index + 3
    return cvImg
##################################
# entry point of the script 
# we first generate the ARUCO code dictionnary
# create the dictionary for markers type
global hMotorLeft
global hMotorRight
global sim
# initializations :
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50)
# create the detector :
detector = cv2.aruco.ArucoDetector(dictionary)
# we then connect to the coppeliaSim remote API  
client = RemoteAPIClient()
sim = client.getObject('sim')
# get the handles to the objects we will be working with
hCam = sim.getObject('/camera')
hMotorLeft = sim.getObject('/moteur_gauche')
hMotorRight = sim.getObject('/moteur_droit')
# START THE SIMULATION : 
sim.startSimulation()
print("coppeliaSim simulation started.. grabbing from the virtual camera")
print("Press the space bar to stop the simulation and exit the program")
# stop the robot 
setRobotVelocities(0.0, 0.0)
#__________________________________________________________________________________________
# grab image from the camera and display it in a window until the user presses the space bar
while True:
    image, resolution = sim.getVisionSensorImg(hCam)
    cvImg = VREP2CV2ImageWrapper(resolution, image) 
    # convert image to grayscale and detect the markers
    ImgGray = cv2.cvtColor(cvImg, cv2.COLOR_BGR2GRAY)
    corners, ids, rejectedImgPoints = detector.detectMarkers(ImgGray)
    # draw the markers location on the image
    cv2.aruco.drawDetectedMarkers(cvImg, corners, ids)
    # display the image with the detected markers  
    cv2.imshow('Camera', cvImg) 
    cKey = cv2.waitKey(iSLEEP_TIME_MS)
    if cKey == ord(' '):
        break
#___________________________________________________________________________________________
sim.stopSimulation()
print("simulation stopped, exiting the program")

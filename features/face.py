# ==================== Feature: face tracking ====================
# After takeoff, detect the largest face in the frame and use PID (proportional-integral-derivative) control on the yaw speed to keep the face centered
# Requires: video
import cv2
import numpy as np

# PID parameters: FACE_PID[0] is the proportional term, FACE_PID[1] the derivative term, FACE_PID[2] the integral term
#   Proportional: the larger the error, the faster the yaw speed
#   Derivative: the faster the error changes, the more extra speed is added, to reduce wobbling
#   Integral: compensates a long-lasting offset; too large an I term can cause oscillation or overshoot. Not used by this program
FACE_PID = [0.4, 0.4, 0]
FACE_CENTER_THRESHOLD = 15   # tolerance around the center, in pixels

face_cascade = None
face_p_error = None # error in the previous frame; None = no face in the previous frame, so no derivative term this frame
face_box = None     # face found in this frame (x, y, w, h), boxed by face_draw

# Uses OpenCV's Haar cascade classifier
# If the file fails to load, OpenCV raises no error and just returns an empty classifier, which fails only at the first face detection
# So check before takeoff that the classifier is not empty
def face_setup():
    global face_cascade
    path = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
    face_cascade = cv2.CascadeClassifier(path)
    if face_cascade.empty():
        raise FeatureError('Cannot load the face classifier (%s)' % path,
                           'Reinstall the opencv-python version listed under "Installation" in the README')
    # Turn off OpenCL: with it on, the first time a face is detected OpenCV spends about 2 s initializing OpenCL;
    # the drone has just taken off, the main loop stalls 2 s, and then sends a yaw speed based on a 2 s old frame. With it off the first detection takes about 0.02 s, and later speed is unchanged
    cv2.ocl.setUseOpenCL(False)

# Runs every frame in flight when no mission is running, priority 20: if a face is detected it sets the yaw speed, otherwise vals is left alone
# This only detects and doesn't draw; the face box is drawn later in face_draw, so photos stay clean
def face_control(vals):
    global face_p_error, face_box
    # No tracking while the video is frozen: in a frozen frame an off-center face never comes back to the center, and the drone would keep turning
    if S['img_stale']:
        face_p_error = None
        return
    img = S['img']
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)  # convert to grayscale
    faces = face_cascade.detectMultiScale(gray, 1.1, 4)  # detect faces; 1.1 is how much the search window grows each step, 4 is how many overlapping boxes it takes to count as a face

    # No face detected: don't control yaw
    if len(faces) == 0:
        face_p_error = None
        return

    # Pick the face with the largest area
    x, y, w, h = max(faces, key=lambda r: r[2] * r[3])
    face_box = (x, y, w, h)

    # Error: x of the face center minus x of the frame center, in pixels; positive means the face is on the right of the frame
    error = (x + w // 2) - img.shape[1] // 2

    # PID: yaw speed = P x error + D x (error - error in the previous frame)
    # No derivative term when a face reappears: with no previous error, taking it as 0 would make the derivative equal the whole error and double the speed
    derivative = 0 if face_p_error is None else error - face_p_error
    speed = FACE_PID[0] * error + FACE_PID[1] * derivative
    speed = int(np.clip(speed, -100, 100))  # limit to -100 to 100
    face_p_error = error  # remember the error

    # Turn only when the error exceeds the threshold; stop turning when the face is centered
    vals[3] = speed if abs(error) > FACE_CENTER_THRESHOLD else 0  # set the yaw value to speed, turning right when the face is on the right; 0 when the face is centered

def face_draw(img):
    global face_box
    # Draw the face box and its center
    if face_box is not None:
        x, y, w, h = face_box
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.circle(img, (x + w // 2, y + h // 2), 5, (0, 255, 0), cv2.FILLED)
    # Status text: yellow Landed on the ground, yellow paused during a mission, green Found when a face is detected in flight, red None when not
    if not me.is_flying:
        overlay('Face: Landed (active after takeoff)', (0, 255, 255))
    elif busy():
        overlay('Face: paused (mission running)', (0, 255, 255))
    elif face_box is not None:
        overlay('Face: Found')
    else:
        overlay('Face: None', (0, 0, 255))
    face_box = None  # the face box is for this frame only; clear it after drawing

# Reset the error after takeoff and after a mission, so an old error can't cause a sudden big turn
def face_reset():
    global face_p_error
    face_p_error = None

register('face', needs=['video'], priority=20, setup=face_setup, control=face_control,
         draw=face_draw, reset=face_reset,
         help='Face tracking: after takeoff, turns automatically to keep the face centered')
# ==================== End of face tracking ====================

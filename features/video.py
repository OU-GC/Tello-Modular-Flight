# ==================== Feature: video stream, shared by the vision features ====================
# Opens the drone's camera view; the top left shows the battery, FPS (frames per second), the running mission, and text other features add with overlay()
# face, gesture and photo all require this feature
import threading
import time
import cv2

VIDEO_WIDTH = 640    # frame width, in pixels
VIDEO_HEIGHT = 480   # frame height, in pixels
# Frame color format: RGB from djitellopy 2.5 on, BGR in 2.4 and earlier
# None = detect from the installed djitellopy version; or set True for RGB or False for BGR
VIDEO_FRAME_IS_RGB = None
# After this many seconds without a new frame, the video counts as frozen. On unstable Wi-Fi the video freezes and djitellopy keeps returning the same old frame without an error;
# a gesture or an off-center face in the old frame would keep acting, e.g. rising or turning forever, so gesture and face do nothing while it is frozen
VIDEO_STALE_TIME = 1.0

video_frame_read = None
video_prev_time = 0   # time of the previous frame, for computing FPS
video_last_new = 0    # when a new frame last arrived, recorded by video_watch()

# Check for a new frame every 0.02 s in the background: djitellopy uses a new array for every frame it decodes
# This can't be checked in the main loop: if the main loop itself stalls, an old frame that arrived during the stall and then froze would look new in the next iteration
def video_watch():
    global video_last_new
    last = None
    while True:
        raw = video_frame_read.frame
        if raw is not last:
            last, video_last_new = raw, time.time()
        time.sleep(0.02)

def video_setup():
    global video_frame_read, VIDEO_FRAME_IS_RGB
    if VIDEO_FRAME_IS_RGB is None:
        try:
            from importlib.metadata import version  # get the installed package version
            VIDEO_FRAME_IS_RGB = tuple(int(v) for v in version('djitellopy').split('.')[:2]) >= (2, 5)
        except Exception:
            VIDEO_FRAME_IS_RGB = True  # if the version can't be found, assume the common 2.5
    print('Frame color format: %s' % ('RGB' if VIDEO_FRAME_IS_RGB else 'BGR'))
    try:
        me.streamon()                          # start the live video stream
        video_frame_read = me.get_frame_read()
        threading.Thread(target=video_watch, daemon=True).start()
    except Exception as e:
        raise FeatureError('Cannot open the video stream (%s: %s)' % (type(e).__name__, e),
                           '1. Windows Firewall must allow Python: click "Allow" in the window that pops up on the first run\n'
                           '   If you clicked deny before: Control Panel > Windows Defender Firewall > Allow an app through > check python.exe\n'
                           '2. The computer must connect directly to the drone Wi-Fi (TELLO-xxxxxx / RMTT-xxxxxx)\n'
                           '3. Restart the drone and try again')

# Get the frame every iteration, in both BGR and RGB
def video_sense():
    global video_prev_time
    raw = video_frame_read.frame
    now = time.time()
    stale = now - video_last_new >= VIDEO_STALE_TIME
    if stale and not S['img_stale']:
        print('Video frozen (no new frame for over %.1f s), gestures and face tracking paused; Wi-Fi may be unstable' % VIDEO_STALE_TIME)
    elif not stale and S['img_stale']:
        print('Video resumed')
    S['img_stale'] = stale
    frame = cv2.resize(raw, (VIDEO_WIDTH, VIDEO_HEIGHT))
    # MediaPipe needs RGB; OpenCV needs BGR to show the window, detect faces and save photos
    if VIDEO_FRAME_IS_RGB:
        S['img_rgb'] = frame
        S['img'] = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    else:
        S['img'] = frame
        S['img_rgb'] = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    fps = 1 / max(now - video_prev_time, 1e-6)  # FPS = 1 / time between two frames; max avoids dividing by 0
    video_prev_time = now
    overlay('Battery: %s%%' % tello_state('bat'))
    overlay('FPS: %d' % fps)
    overlay('Temp: %sC' % tello_state('temph'))  # highest mainboard temperature; the SDK 3.0 user guide says the drone shuts down when too hot
    if stale:
        overlay('VIDEO FROZEN %.1fs' % (now - video_last_new), (0, 0, 255))

# priority 100: write the text and show the window after every feature has drawn
def video_draw(img):
    if S['mission']:
        overlay('Mission: %s' % S['mission'], (0, 255, 255))
    # Line i is written at (10, 20 + 25 * i): 10 px from the left, 25 px per line; 0.6 is the font size, 1 the line thickness
    for i, (text, color) in enumerate(S['lines']):
        cv2.putText(img, text, (10, 20 + 25 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1)
    cv2.imshow('Tello Camera', img)
    cv2.waitKey(1)

def video_cleanup():
    cv2.destroyAllWindows()

# setup and sense have priority 0 and run first; draw has 100 and runs last
register('video', priority={'setup': 0, 'sense': 0, 'draw': 100},
         setup=video_setup, sense=video_sense, draw=video_draw, cleanup=video_cleanup)
# ==================== End of video stream ====================

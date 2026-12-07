# ==================== Feature: photo ====================
# Press z, or type photo in text mode, to save the current camera frame as "timestamp.jpg"
# It saves the clean frame, before any boxes or text are drawn on it
# Requires: video
import os
import time
import cv2

PHOTO_DIR = 'Resources/Images'   # folder for saved photos

photo_clean = None   # this frame before anything is drawn on it

# Create the photo folder if it doesn't exist
def photo_setup():
    os.makedirs(PHOTO_DIR, exist_ok=True)

# priority 10: copy the frame after video gets it and before other features draw on it
def photo_sense():
    global photo_clean
    photo_clean = S['img'].copy()

def photo_take():
    if photo_clean is None:
        print('No frame yet, cannot take a photo')
        return
    path = '%s/%s.jpg' % (PHOTO_DIR, time.time())  # the file name is the current time in seconds, e.g. 1730000000.123.jpg
    cv2.imwrite(path, photo_clean)
    print('Photo saved: %s' % path)

register('photo', needs=['video'], priority=10, setup=photo_setup, sense=photo_sense,
         actions=[action('z', 'photo', 'take a photo', photo_take, instant=True)])
# ==================== End of photo ====================

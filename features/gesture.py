# ==================== Feature: gesture control ====================
# Gestures: up, down, left and right all use "only the index finger extended", judged by where the index finger points
#   only the index finger, pointing up                   → UP    rise
#   only the index finger, pointing down                 → DOWN  descend
#   only the index finger, pointing to the frame's left  → LEFT  turn left
#   only the index finger, pointing to the frame's right → RIGHT turn right
#   open palm, four fingers straight                     → LAND  land; during a mission it also aborts the mission and lands
# No thumb for rising/descending: thumbs-up and pointing sideways are two hand shapes, and a slightly bent index finger in a thumbs-up was often taken as pointing sideways; using only the index finger leaves a single hand shape
# A gesture must be held GESTURE_HOLD_TIME seconds to take effect, the landing gesture GESTURE_LAND_HOLD_TIME seconds
# A gesture still showing at takeoff or when a mission ends must be dropped and made again to take effect
# Requires: video
import math
import time
import cv2
import mediapipe as mp

GESTURE_SPEED = 30        # up/down and yaw speed for gesture control, range 10 to 100, one value shared by both
GESTURE_HOLD_TIME = 0.5   # seconds a gesture must be held before it takes effect, to avoid accidental triggers
GESTURE_LAND_HOLD_TIME = 1.0  # an open palm lands the drone, the biggest effect, so it must be held a bit longer
# The index finger counts as straight only when its tip is farther from its base than this multiple of the palm size. In a fist the index finger is often only slightly bent, and without this condition it would be taken as pointing
# While a hand is in the frame, the top left shows the current multiple (Index): try a fist and pointing a few times each, and set this between the two values
GESTURE_POINT_LEN = 0.7
# The index finger must be within this angle of up, down, left or right, in degrees; pointing diagonally doesn't count, so it won't jump between two directions
GESTURE_POINT_ANGLE = 30
# MediaPipe thresholds, range 0.0 to 1.0
# A portrait in the background can be taken as an open palm; raising the tracking threshold, e.g. to 0.8, prevents it but may make real hands harder to detect
GESTURE_DETECTION_CONFIDENCE = 0.5  # detection confidence threshold; higher is stricter
GESTURE_TRACKING_CONFIDENCE = 0.5   # tracking confidence threshold; higher makes the background less likely to be taken as a hand

gesture_mp_hands = mp.solutions.hands                  # MediaPipe hand detection module
gesture_mp_drawing = mp.solutions.drawing_utils        # drawing utilities
gesture_mp_styles = mp.solutions.drawing_styles        # default drawing styles
gesture_hands = None
gesture_results = None   # detection results for this frame
gesture_last = None      # gesture in the previous frame
gesture_start = 0        # when the current gesture started
gesture_active = None    # the gesture held long enough to be in effect
gesture_blocked = None   # gesture still showing at takeoff or when a mission ended; ignored until the gesture changes
gesture_index_len = None # index finger length in this frame as a multiple of the palm size, shown in the window, for tuning GESTURE_POINT_LEN

# ============ Hand detection settings ============
def gesture_setup():
    global gesture_hands
    gesture_hands = gesture_mp_hands.Hands(
        static_image_mode=False,  # False = video stream mode, True = still image mode
        max_num_hands=2,  # max number of hands to detect, 1 to 2; gestures are judged from the first hand only
        min_detection_confidence=GESTURE_DETECTION_CONFIDENCE,
        min_tracking_confidence=GESTURE_TRACKING_CONFIDENCE
    )

# Distance between two hand landmarks, in pixels
def gesture_distance(p1, p2, w, h):
    return math.hypot((p1.x - p2.x) * w, (p1.y - p2.y) * h)

# Judge the gesture from the hand landmarks; returns 'UP', 'DOWN', 'LEFT', 'RIGHT', 'LAND' or None
# lm[n] is one of the 21 landmarks, e.g. 0 is the wrist and 8 the index fingertip; x and y are fractions from 0 to 1, and a smaller y is higher up
def gesture_judge(results, w, h):
    global gesture_index_len
    gesture_index_len = None
    # No hand detected
    if not results.multi_hand_landmarks:
        return None

    lm = results.multi_hand_landmarks[0].landmark  # the 21 landmarks of the first hand only
    hand_size = gesture_distance(lm[0], lm[9], w, h)  # palm size, i.e. wrist to middle finger base, used as the scale

    # Whether the index, middle, ring and little fingers are straight: straight when the tip is farther from the wrist than the second joint
    fingers = []
    for tip, pip in [(8, 6), (12, 10), (16, 14), (20, 18)]:  # each pair is (tip, second joint)
        fingers.append(gesture_distance(lm[tip], lm[0], w, h) > gesture_distance(lm[pip], lm[0], w, h))
    # fingers = [index, middle, ring, little], True = straight

    # The index finger must also be long enough to count as straight: in a fist it is often only slightly bent, with the tip just farther from the wrist than the second joint, so it would count as straight
    # and then as pointing. A slightly bent index finger has its tip close to its base
    gesture_index_len = gesture_distance(lm[8], lm[5], w, h) / max(hand_size, 1e-6)
    if fingers[0] and gesture_index_len < GESTURE_POINT_LEN:
        fingers[0] = False

    # Open palm: all four fingers straight
    if all(fingers):
        return 'LAND'

    # Only the index finger straight: judge up/down/left/right from where it points
    if fingers == [True, False, False, False]:
        dx = (lm[8].x - lm[5].x) * w   # horizontal distance from the index base to its tip; positive points to the right of the frame
        dy = (lm[8].y - lm[5].y) * h   # vertical distance from the index base to its tip; the image y axis points down, so negative points up
        # The angle to the nearest direction must be within GESTURE_POINT_ANGLE; pointing diagonally doesn't count
        if math.degrees(math.atan2(min(abs(dx), abs(dy)), max(abs(dx), abs(dy)))) > GESTURE_POINT_ANGLE:
            return None
        if abs(dx) > abs(dy):
            return 'RIGHT' if dx > 0 else 'LEFT'
        return 'UP' if dy < 0 else 'DOWN'

    return None

# Runs every frame, whether flying or not and whether a mission is running or not: detect hands and judge the gesture
def gesture_sense():
    global gesture_results, gesture_last, gesture_start, gesture_active, gesture_blocked
    h, w = S['img'].shape[:2]
    if S['img_stale']:
        gesture = None  # don't judge while the video is frozen: a gesture in a frozen frame would act forever, e.g. pointing up would keep rising
    else:
        gesture_results = gesture_hands.process(S['img_rgb'])
        gesture = gesture_judge(gesture_results, w, h)
    was_active = gesture_active

    # A gesture must be held GESTURE_HOLD_TIME seconds to take effect, the landing gesture GESTURE_LAND_HOLD_TIME seconds; it stops as soon as the gesture changes
    if gesture != gesture_last:
        gesture_last = gesture
        gesture_start = time.time()
    if gesture != gesture_blocked:
        gesture_blocked = None  # the gesture changed: unblock
    hold_time = GESTURE_LAND_HOLD_TIME if gesture == 'LAND' else GESTURE_HOLD_TIME
    held = time.time() - gesture_start >= hold_time
    gesture_active = gesture if held and gesture_blocked is None else None  # in effect only when held long enough and not blocked
    # Log when the active gesture changes: when the drone turns, this tells whether a gesture was judged left/right or face tracking caused it
    if gesture_active != was_active:
        write_log('Gesture: %s → %s%s' % (was_active, gesture_active, '' if gesture_index_len is None
                                       else ' (index %.2fx)' % gesture_index_len))

    # Land on an open palm. control doesn't run during a mission, so this is in sense, which can also abort a mission and land
    # Request a landing only once, in the frame where the gesture takes effect: between aborting and finishing the landing the mission name isn't land yet, and a palm held open would request it every frame
    if gesture_active == 'LAND' and was_active != 'LAND' and me.is_flying and S['mission'] != 'land':
        print('Gesture: open palm → land')
        request_land()

# Runs in flight when no mission is running; priority 30 overrides face tracking (20) and the keyboard speeds
# vals = [left/right, forward/back, up/down, yaw]
def gesture_control(vals):
    # Yaw priority: gesture, face tracking, keyboard
    if gesture_active == 'LEFT':
        vals[3] = -GESTURE_SPEED  # gesture LEFT: negative yaw value, the drone turns left
    elif gesture_active == 'RIGHT':
        vals[3] = GESTURE_SPEED   # gesture RIGHT: positive yaw value, the drone turns right
    # Up/down priority: gesture, keyboard
    if gesture_active == 'UP':
        vals[2] = GESTURE_SPEED   # gesture UP: positive up/down value, the drone rises
    elif gesture_active == 'DOWN':
        vals[2] = -GESTURE_SPEED  # gesture DOWN: negative up/down value, the drone descends

# Draw the hand skeletons and left/right hand labels on the frame, and show the hand count and gesture status
def gesture_draw(img):
    results = gesture_results
    hand_count = 0
    if results is not None and results.multi_hand_landmarks:
        h, w = img.shape[:2]
        hand_count = len(results.multi_hand_landmarks)
        for hand_idx, hand_landmarks in enumerate(results.multi_hand_landmarks):
            # Draw the hand skeleton, with its 21 landmarks and connections
            gesture_mp_drawing.draw_landmarks(
                img, hand_landmarks, gesture_mp_hands.HAND_CONNECTIONS,
                gesture_mp_styles.get_default_hand_landmarks_style(),
                gesture_mp_styles.get_default_hand_connections_style())

            handedness = results.multi_handedness[hand_idx]
            hand_label = handedness.classification[0].label  # Left or Right (hand)
            hand_score = handedness.classification[0].score  # recognition confidence, 0.0 to 1.0
            # MediaPipe assumes a mirrored (horizontally flipped) input, but the drone view isn't flipped, so swap left and right
            hand_label = 'Left' if hand_label == 'Right' else 'Right'

            # Show the hand type and confidence above the wrist, kept inside the frame
            wrist = hand_landmarks.landmark[gesture_mp_hands.HandLandmark.WRIST]
            text_x = min(max(int(wrist.x * w) - 50, 0), w - 110)
            text_y = min(max(int(wrist.y * h) - 20, 20), h - 10)
            cv2.putText(img, '%s (%.2f)' % (hand_label, hand_score), (text_x, text_y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

    overlay('Hands: %d' % hand_count)
    if gesture_index_len is not None:  # index finger length multiple; it counts as straight at GESTURE_POINT_LEN or more
        overlay('Index: %.2f (point >= %.2f)' % (gesture_index_len, GESTURE_POINT_LEN))
    # Status text: yellow on the ground, with a hint that gestures work after takeoff; in flight green for an active gesture, yellow for a blocked one, red for none
    if not me.is_flying:
        overlay('Gesture: %s (active after takeoff)' % gesture_active, (0, 255, 255))
    elif gesture_active:
        overlay('Gesture: %s' % gesture_active)
    elif gesture_blocked:
        overlay('Gesture: %s ignored (change hand first)' % gesture_blocked, (0, 255, 255))
    else:
        overlay('Gesture: None', (0, 0, 255))

# Block a gesture still showing at takeoff or when a mission ends, so an open palm that happens to be in view doesn't land the drone right after takeoff
def gesture_reset():
    global gesture_blocked
    gesture_blocked = gesture_last

def gesture_cleanup():
    if gesture_hands is not None:
        gesture_hands.close()  # close the MediaPipe hand detection model

register('gesture', needs=['video'], priority=30, setup=gesture_setup, sense=gesture_sense,
         control=gesture_control, draw=gesture_draw, reset=gesture_reset, cleanup=gesture_cleanup,
         help='Gestures: index finger up/down to rise/descend, left/right to turn (hold %.1f s), open palm to land (hold %.1f s)'
              % (GESTURE_HOLD_TIME, GESTURE_LAND_HOLD_TIME))
# ==================== End of gesture ====================

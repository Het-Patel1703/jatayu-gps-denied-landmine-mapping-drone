"""
gestures.py  -  BONUS: start the mission with a hand gesture.

Needs a USB webcam that looks FORWARD at the person (the Pi camera looks
down at the ground). Uses Google MediaPipe "Hands", which finds 21 points
(landmarks) on a hand: wrist, knuckles, finger tips ...

Rule used here: a finger is "up" when its TIP is higher in the picture
than the joint below it.  5 fingers up (open palm) held for 1 second = START.

Install on the Pi:  pip install mediapipe   (64-bit Raspberry Pi OS)
Test on a laptop:   python gestures.py
Not needed for the PoC if you use the button - add it only if time allows.
"""
import time

import cv2

TIPS = [8, 12, 16, 20]          # index, middle, ring, little finger tips
PIPS = [6, 10, 14, 18]          # the joint two below each tip


def count_fingers(hand, handedness_label):
    lm = hand.landmark
    up = sum(1 for t, p in zip(TIPS, PIPS) if lm[t].y < lm[p].y)
    # thumb: compare x instead of y (it sticks out sideways)
    if handedness_label == "Right":
        up += 1 if lm[4].x < lm[3].x else 0
    else:
        up += 1 if lm[4].x > lm[3].x else 0
    return up


def wait_for_open_palm(camera_index=0, hold_s=1.0, show=False):
    import mediapipe as mp
    hands = mp.solutions.hands.Hands(max_num_hands=1,
                                     min_detection_confidence=0.6)
    cap = cv2.VideoCapture(camera_index)
    since = None
    print("[gesture] show an OPEN PALM to the camera to start")
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        fingers = 0
        if res.multi_hand_landmarks:
            label = res.multi_handedness[0].classification[0].label
            fingers = count_fingers(res.multi_hand_landmarks[0], label)
        if fingers == 5:
            since = since or time.time()
            if time.time() - since >= hold_s:
                print("[gesture] OPEN PALM -> START")
                cap.release()
                return "gesture"
        else:
            since = None
        if show:
            cv2.putText(frame, f"fingers: {fingers}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            cv2.imshow("gesture", frame)
            if cv2.waitKey(1) == 27:
                break
    cap.release()
    return None


if __name__ == "__main__":
    wait_for_open_palm(show=True)

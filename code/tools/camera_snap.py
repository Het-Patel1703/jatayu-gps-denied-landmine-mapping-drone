"""
tools/camera_snap.py  -  check the Pi camera and record test material.
  python3 tools/camera_snap.py photo            -> saves snap.jpg
  python3 tools/camera_snap.py video 60         -> records 60 s to test.mp4
Then copy to your laptop:  scp pi@<pi-ip>:~/robofest/snap.jpg .
"""
import sys
import time

from picamera2 import Picamera2

cam = Picamera2()
if sys.argv[1] == "photo":
    cam.configure(cam.create_still_configuration(main={"size": (1640, 1232)}))
    cam.start()
    time.sleep(2)                          # let exposure settle
    cam.capture_file("snap.jpg")
    print("saved snap.jpg")
else:
    from picamera2.encoders import H264Encoder
    from picamera2.outputs import FfmpegOutput
    secs = int(sys.argv[2]) if len(sys.argv) > 2 else 30
    cam.configure(cam.create_video_configuration(main={"size": (640, 480)},
                                                raw={"size": (1640, 1232)}))
    cam.start_recording(H264Encoder(), FfmpegOutput("test.mp4"))
    print(f"recording {secs} s ...")
    time.sleep(secs)
    cam.stop_recording()
    print("saved test.mp4")

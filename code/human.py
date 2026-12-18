"""
human.py  -  how the "person-at-risk" gives the START command.

Option 1 (default, most reliable): a push button on the drone.
   Wiring: one leg of the button -> GPIO17, other leg -> any GND pin.
   gpiozero turns on the Pi's internal pull-up resistor for us.
Option 2 (bonus): hand gesture with a forward USB webcam -> gestures.py
On a laptop (no GPIO) it simply waits for you to press Enter.
"""


def wait_for_start_button(pin):
    try:
        from gpiozero import Button
        button = Button(pin, pull_up=True, bounce_time=0.05)
        print(f"[human] press the START button (GPIO{pin}) ...")
        button.wait_for_press()
        print("[human] button pressed!")
        return "button"
    except Exception as e:
        print(f"[human] no GPIO here ({e.__class__.__name__}); press Enter to start")
        input()
        return "keyboard"

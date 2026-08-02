import time
try:
    import Jetson.GPIO as GPIO
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(18, GPIO.OUT)
except ImportError:
    GPIO = None

_BUZZER_PIN = 18


def on():
    if GPIO is not None:
        GPIO.output(_BUZZER_PIN, 1)


def off():
    if GPIO is not None:
        GPIO.output(_BUZZER_PIN, 0)


def beep(interval, repeat, sleep=time.sleep):
    for _ in range(repeat):
        on()
        sleep(interval)
        off()
        sleep(interval)

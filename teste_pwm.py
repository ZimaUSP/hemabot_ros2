from gpiozero import PWMLED
from time import sleep

led = PWMLED(18, frequency=1000)   # GPIO17, 1 kHz

print("Fade infinito no GPIO17. Ctrl+C para parar.")

try:
    while True:
        # Sobe o brilho (0% a 100%)
        for i in range(101):
            led.value = i / 100
            sleep(0.01)

        # Desce o brilho (100% a 0%)
        for i in range(100, -1, -1):
            led.value = i / 100
            sleep(0.01)

except KeyboardInterrupt:
    pass
finally:
    led.off()
    led.close()
